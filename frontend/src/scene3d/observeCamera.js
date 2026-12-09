import * as THREE from 'three';

const MIN_VIEW_DIST = 2.2;
const SIDE_SWITCH_COOLDOWN_S = 1.25;
const CUTAWAY_ON_DELAY_S = 0.42;
const CUTAWAY_OFF_DELAY_S = 0.95;

function damp(current, target, lambda, dt) {
  return current + (target - current) * (1 - Math.exp(-lambda * dt));
}

function shortestAngleRad(from, to) {
  let diff = (to - from + Math.PI) % (Math.PI * 2);
  if (diff < 0) diff += Math.PI * 2;
  return diff - Math.PI;
}

/** Collect structural meshes that can block the camera view (walls, buildings, pillars, upper slabs). */
export function collectObserveOccluders(staticRoot) {
  const occluders = [];
  if (!staticRoot) return occluders;
  staticRoot.traverse((obj) => {
    if (!obj.isMesh || obj.isInstancedMesh) return;
    if (obj.userData.planEdge || obj.userData.planOnly || obj.userData.mapOverlay) return;
    if (obj.userData.observeOccluder) {
      occluders.push(obj);
    }
  });
  return occluders;
}

/** Return safe camera elevation cap below indoor ceilings/roofs, or null if open-air. */
function getActiveCeilingCapY(worldX, worldZ, elevY, roofVolumes) {
  if (!roofVolumes || roofVolumes.length === 0) return null;
  let cap = Infinity;
  for (let i = 0; i < roofVolumes.length; i++) {
    const rv = roofVolumes[i];
    if (elevY < rv.floorY - 0.5 || elevY >= rv.ceilingY - 0.2) continue;
    for (let j = 0; j < rv.rects.length; j++) {
      const r = rv.rects[j];
      if (worldX >= r.minX - 0.6 && worldX <= r.maxX + 0.6 && worldZ >= r.minZ - 0.6 && worldZ <= r.maxZ + 0.6) {
        cap = Math.min(cap, rv.ceilingY - 0.42);
        break;
      }
    }
  }
  return cap < Infinity ? cap : null;
}

export function createObserveCameraController() {
  const raycaster = new THREE.Raycaster();
  const dirVec = new THREE.Vector3();
  const candPos = new THREE.Vector3();
  const centerPos = new THREE.Vector3();
  const altPos = new THREE.Vector3();
  const highPos = new THREE.Vector3();
  const targetLook = new THREE.Vector3();
  const anchorPos = new THREE.Vector3();

  let initialized = false;
  let lastKey = '';
  let smoothAzimuth = Math.PI * 0.78;
  let smoothHeightOffset = 0.55;
  let smoothDist = 4.2;
  let smoothTarget = new THREE.Vector3();
  let smoothCamPos = new THREE.Vector3();
  let sideSign = 1;
  let sideCooldown = 0;
  let occludedTimer = 0;
  let clearTimer = 0;
  let autoCutaway = false;
  let zoomFactor = 1.0;

  function reset() {
    initialized = false;
    lastKey = '';
    sideSign = 1;
    sideCooldown = 0;
    occludedTimer = 0;
    clearTimer = 0;
    autoCutaway = false;
    zoomFactor = 1.0;
  }

  function adjustZoom(deltaY) {
    zoomFactor = THREE.MathUtils.clamp(zoomFactor * (deltaY > 0 ? 1.08 : 0.92), 0.72, 1.55);
  }

  function testOcclusion(origin, camPos, occluders) {
    if (!occluders || occluders.length === 0) return Infinity;
    dirVec.subVectors(camPos, origin);
    const len = dirVec.length();
    if (len < 0.25) return Infinity;
    dirVec.divideScalar(len);
    raycaster.set(origin, dirVec);
    raycaster.near = 0.25;
    raycaster.far = len;
    const hits = raycaster.intersectObjects(occluders, false);
    for (const h of hits) {
      if (h.object.visible) return h.distance;
    }
    return Infinity;
  }

  function computeLookAhead(pose, rawData) {
    const yawRad = THREE.MathUtils.degToRad(pose.yaw || 0);
    const bodyFwdX = Math.cos(yawRad);
    const bodyFwdZ = Math.sin(yawRad);
    const path = rawData?.planned_path;
    const speed = rawData?.speed_mps || 0;

    if (!path || path.length === 0) {
      return { fwdX: bodyFwdX, fwdZ: bodyFwdZ, leadDist: 0.35, hasRoute: false };
    }

    // Walk up to ~3.2m along planned path to preview doors, ramps, and upcoming turns
    let prevX = pose.x;
    let prevY = pose.y;
    let accum = 0;
    let sampleX = path[0][0];
    let sampleY = path[0][1];
    for (const pt of path) {
      const seg = Math.hypot(pt[0] - prevX, pt[1] - prevY);
      if (accum + seg >= 2.8) {
        const ratio = seg > 1e-4 ? (2.8 - accum) / seg : 1;
        sampleX = prevX + (pt[0] - prevX) * ratio;
        sampleY = prevY + (pt[1] - prevY) * ratio;
        break;
      }
      accum += seg;
      prevX = pt[0];
      prevY = pt[1];
      sampleX = pt[0];
      sampleY = pt[1];
    }

    const dx = sampleX - pose.x;
    const dy = sampleY - pose.y;
    const dist = Math.hypot(dx, dy);
    if (dist < 0.25) {
      return { fwdX: bodyFwdX, fwdZ: bodyFwdZ, leadDist: 0.4, hasRoute: true };
    }
    const pathFwdX = dx / dist;
    const pathFwdZ = dy / dist;
    const dot = pathFwdX * bodyFwdX + pathFwdZ * bodyFwdZ;
    // If reversing (path behind chassis heading > 110 deg), avoid spinning camera wildly
    const reversing = speed > 0.08 && dot < -0.35;
    if (reversing) {
      return { fwdX: bodyFwdX, fwdZ: bodyFwdZ, leadDist: 0.3, hasRoute: true, stableHeading: true };
    }
    return {
      fwdX: pathFwdX,
      fwdZ: pathFwdZ,
      leadDist: Math.min(1.25, 0.45 + Math.min(dist, 3.0) * 0.25),
      hasRoute: true,
      stableHeading: speed < 0.12 && dist < 0.8,
    };
  }

  function update({
    camera,
    dt,
    sceneId,
    terminalId,
    visualState,
    rawData,
    occluders,
    roofVolumes,
    isUgv,
    onAutoCutawayChange,
  }) {
    if (!visualState) return { autoCutaway };

    const key = `${sceneId}:${terminalId}`;
    const switching = key !== lastKey;
    lastKey = key;

    const pose = visualState.pose;
    const baseZ = pose.z || 0;
    const lift = isUgv ? (visualState.lift_height ?? 0.8) : 0.0;
    // Frame from wheel/foot ground contact (baseZ) to antenna top / dog back
    const bodyTop = isUgv ? Math.max(0.75, lift + 0.25) : 0.72;
    const halfFovRad = THREE.MathUtils.degToRad((camera.fov || 44) * 0.5);
    const frameDist = ((bodyTop * 0.54) / Math.max(0.2, Math.tan(halfFovRad) * 0.62)) * zoomFactor;
    const desiredDist = Math.max(isUgv ? 3.5 : 2.9, frameDist);
    const ceilingCapY = getActiveCeilingCapY(pose.x, pose.y, baseZ, roofVolumes);
    const lookCenterY = baseZ + (isUgv ? Math.max(0.42, bodyTop * 0.43) : 0.36);
    const maxHOff = ceilingCapY !== null ? Math.max(0.45, ceilingCapY - lookCenterY) : Infinity;

    const ahead = computeLookAhead(pose, rawData);
    // In Three.js: world X = pose.x, world Z = pose.y, camera behind heading => azimuth atan2(-fwdZ, -fwdX)
    const behindAngle = Math.atan2(-ahead.fwdZ, -ahead.fwdX);
    const sideAngle = sideSign * 0.42;
    const targetAzimuth = behindAngle + sideAngle;

    if (!initialized) {
      smoothAzimuth = targetAzimuth;
      smoothDist = desiredDist;
      const initHOff = isUgv ? Math.max(1.45, bodyTop * 0.92 + 0.85) : 1.38;
      smoothHeightOffset = Math.min(initHOff, maxHOff);
      smoothTarget.set(
        pose.x + ahead.fwdX * ahead.leadDist,
        lookCenterY,
        pose.y + ahead.fwdZ * ahead.leadDist
      );
      const initCamY = Math.max(baseZ + 0.65, smoothTarget.y + smoothHeightOffset);
      smoothCamPos.set(
        smoothTarget.x + Math.cos(smoothAzimuth) * smoothDist,
        ceilingCapY !== null ? Math.min(initCamY, ceilingCapY) : initCamY,
        smoothTarget.z + Math.sin(smoothAzimuth) * smoothDist
      );
      camera.position.copy(smoothCamPos);
      camera.lookAt(smoothTarget);
      initialized = true;
      return { autoCutaway };
    }

    sideCooldown = Math.max(0, sideCooldown - dt);

    // Smooth target point (keeps terminal in lower-middle frame with forward look-ahead)
    targetLook.set(
      pose.x + ahead.fwdX * ahead.leadDist,
      lookCenterY,
      pose.y + ahead.fwdZ * ahead.leadDist
    );
    const targetRate = switching ? 5.5 : 8.5;
    smoothTarget.x = damp(smoothTarget.x, targetLook.x, targetRate, dt);
    smoothTarget.y = damp(smoothTarget.y, targetLook.y, switching ? 5.5 : 7.0, dt);
    smoothTarget.z = damp(smoothTarget.z, targetLook.z, targetRate, dt);

    if (!ahead.stableHeading || switching) {
      const azRate = switching ? 5.0 : ahead.hasRoute ? 3.2 : 1.2;
      smoothAzimuth += shortestAngleRad(smoothAzimuth, targetAzimuth) * (1 - Math.exp(-azRate * dt));
    }

    const rawBaseHOff = isUgv ? Math.max(1.45, bodyTop * 0.86 + 0.9) : 1.38;
    const baseHeightOffset = Math.min(rawBaseHOff, maxHOff);
    anchorPos.set(pose.x, baseZ + Math.min(bodyTop * 0.45, 0.55), pose.y);

    let bestDist = desiredDist;
    let bestHOff = baseHeightOffset;
    let bestHit = Infinity;

    candPos.set(
      smoothTarget.x + Math.cos(smoothAzimuth) * desiredDist,
      smoothTarget.y + baseHeightOffset,
      smoothTarget.z + Math.sin(smoothAzimuth) * desiredDist
    );
    const primaryHit = testOcclusion(anchorPos, candPos, occluders);
    bestHit = primaryHit;

    if (primaryHit < desiredDist - 0.35) {
      if (sideCooldown <= 0) {
        // Prefer centered corridor axis behind terminal before flipping sides
        if (sideSign !== 0) {
          centerPos.set(
            smoothTarget.x + Math.cos(behindAngle) * desiredDist,
            smoothTarget.y + baseHeightOffset,
            smoothTarget.z + Math.sin(behindAngle) * desiredDist
          );
          const centerHit = testOcclusion(anchorPos, centerPos, occluders);
          if (centerHit > bestHit + 0.45) {
            sideSign = 0;
            sideCooldown = SIDE_SWITCH_COOLDOWN_S;
            bestHit = centerHit;
            bestHOff = baseHeightOffset;
          }
        }
        if (bestHit < desiredDist - 0.35) {
          const altSide = sideSign === 0 ? 1 : -sideSign;
          const altAz = behindAngle + altSide * 0.48;
          const altHOff = Math.min(baseHeightOffset + 0.35, maxHOff);
          altPos.set(
            smoothTarget.x + Math.cos(altAz) * desiredDist,
            smoothTarget.y + altHOff,
            smoothTarget.z + Math.sin(altAz) * desiredDist
          );
          const altHit = testOcclusion(anchorPos, altPos, occluders);
          if (altHit > bestHit + 0.85) {
            sideSign = altSide;
            sideCooldown = SIDE_SWITCH_COOLDOWN_S;
            bestHit = altHit;
            bestHOff = altHOff;
          }
        }
      }
      if (bestHit < desiredDist - 0.35) {
        const highHOff = Math.min(baseHeightOffset + 1.15, maxHOff);
        if (highHOff > bestHOff + 0.15) {
          highPos.set(
            smoothTarget.x + Math.cos(smoothAzimuth) * desiredDist,
            smoothTarget.y + highHOff,
            smoothTarget.z + Math.sin(smoothAzimuth) * desiredDist
          );
          const highHit = testOcclusion(anchorPos, highPos, occluders);
          if (highHit > bestHit + 0.65) {
            bestHit = highHit;
            bestHOff = highHOff;
          }
        }
      }
      if (bestHit < desiredDist - 0.35) {
        bestDist = Math.max(Math.max(MIN_VIEW_DIST, bodyTop * 0.95), bestHit - 0.38);
      }
    }

    // Sustained occlusion detection triggers temporary cutaway with hysteresis
    const severelyBlocked = bestHit < desiredDist * 0.66;
    if (severelyBlocked) {
      occludedTimer += dt;
      clearTimer = 0;
      if (!autoCutaway && occludedTimer >= CUTAWAY_ON_DELAY_S) {
        autoCutaway = true;
        onAutoCutawayChange?.(true);
      }
    } else {
      clearTimer += dt;
      occludedTimer = 0;
      if (autoCutaway && clearTimer >= CUTAWAY_OFF_DELAY_S) {
        autoCutaway = false;
        onAutoCutawayChange?.(false);
      }
    }

    smoothDist = damp(smoothDist, bestDist, switching ? 6.0 : 5.5, dt);
    smoothHeightOffset = damp(smoothHeightOffset, bestHOff, 5.0, dt);

    const desiredCamX = smoothTarget.x + Math.cos(smoothAzimuth) * smoothDist;
    const rawCamY = Math.max(baseZ + 0.65, smoothTarget.y + smoothHeightOffset);
    const desiredCamY = ceilingCapY !== null ? Math.min(rawCamY, ceilingCapY) : rawCamY;
    const desiredCamZ = smoothTarget.z + Math.sin(smoothAzimuth) * smoothDist;

    const camRate = switching ? 5.5 : 7.5;
    smoothCamPos.x = damp(smoothCamPos.x, desiredCamX, camRate, dt);
    smoothCamPos.y = damp(smoothCamPos.y, desiredCamY, camRate, dt);
    smoothCamPos.z = damp(smoothCamPos.z, desiredCamZ, camRate, dt);

    camera.position.copy(smoothCamPos);
    camera.lookAt(smoothTarget);
    return { autoCutaway };
  }

  return { reset, adjustZoom, update };
}
