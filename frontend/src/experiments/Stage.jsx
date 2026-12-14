import React, { useEffect, useRef, useState } from 'react'
import { openDevice } from './Devices'
import * as T from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { buildSceneGroup, disposeGroup } from '../scene3d/sceneBuilder'
import { createSceneTextures, disposeSceneTextures } from '../scene3d/sceneMaterials'
import { terminalModel } from '../scene3d/robotModels'

const vector = ([x, y, z, h]) => new T.Vector3(x, z + h, y)
const blue = 0x1762cb,
  orange = 0xd76513
function mesh(parent, geometry, color) {
  const m = new T.Mesh(geometry, new T.MeshStandardMaterial({ color }))
  parent.add(m)
  return m
}
function line(parent, points, color) {
  const l = new T.Line(
    new T.BufferGeometry().setFromPoints(points),
    new T.LineBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.84 }),
  )
  l.renderOrder = 8
  parent.add(l)
  return l
}
function build(host, scene, data, labels) {
  const world = new T.Scene(),
    camera = new T.PerspectiveCamera(44, 1, 0.04, 1300)
  const closeup = new T.PerspectiveCamera(40, 1.5, 0.04, 350)
  const inset = host.querySelector('small')
  const renderer = new T.WebGLRenderer({ antialias: true })
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.6))
  host.prepend(renderer.domElement)
  world.background = new T.Color(0xe1ecf5)
  const controls = new OrbitControls(camera, renderer.domElement)
  controls.maxPolarAngle = Math.PI * 0.493
  const textures = createSceneTextures()
  const layout = buildSceneGroup({ ...scene, survey: null, waypoints: [] }, textures)
  layout.setView('OBSERVE', true)
  const sun = new T.DirectionalLight(0xfff7ea, 2.1)
  sun.position.set(-6, 14, 5)
  world.add(layout.root, new T.HemisphereLight(0xffffff, 0xd0dbef, 2), sun)
  const { frames } = data
  const bounds = new T.Box3()
  for (const f of frames) for (const p of [f.a, f.b, f.r]) if (p) bounds.expandByPoint(vector(p))
  const size = bounds.getSize(new T.Vector3()),
    center = bounds.getCenter(new T.Vector3())
  let mode = '总览',
    index = 0
  const keys = ['a', 'b', 'r']
  const models = keys.map((key, i) => {
    const p = frames.find((f) => f[key])?.[key]
    if (!p) return null
    const color = [blue, orange, 0x008870][i]
    const role = ['tx', 'rx', 'relay'][i]
    const terminalId =
      p[4] === '狗'
        ? 'dog_01'
        : p[4] === '车'
          ? i === 1 && frames[0].a[4] === '车'
            ? 'ugv_02'
            : 'ugv_01'
          : null
    const robot = terminalId ? terminalModel(terminalId, role) : null
    if (robot) world.add(robot.root)
    const holder = new T.Group()
    world.add(holder)
    const pole = mesh(holder, new T.CylinderGeometry(0.035, 0.055, 1, 10), 0x475569)
    const head = mesh(holder, new T.SphereGeometry(0.15, 16, 10), color)
    if (!robot) mesh(holder, new T.CylinderGeometry(0.28, 0.36, 0.12, 12), 0x36495a)
    const arrow = new T.ArrowHelper(new T.Vector3(1, 0, 0), new T.Vector3(), 1, color)
    holder.add(arrow)
    labels[i].textContent = ['发射', '接收', '中继'][i] + ' · ' + p[4]
    const radio = mesh(holder, new T.BoxGeometry(0.29, 0.13, 0.2), 0x166a67)
    radio.userData.device = role
    head.userData.device = 'ant_' + role
    pole.userData.device = 'ant_' + role
    if (robot?.beamAnchor) {
      pole.visible = head.visible = false
      radio.position.x = 0.19
    }
    return { robot, holder, pole, head, arrow, radio }
  })
  const panel = mesh(world, new T.BoxGeometry(0.15, 2.6, 2.4), 0x708090)
  panel.position.set(7.5, 1.3, 5)
  const beam = line(world, [center, center, center], 0x009984)
  const tracks = []
  if (data.config.speed) {
    for (const key of ['a', 'b']) {
      const l = line(
        world,
        frames.map((f) => vector(f[key])),
        key === 'a' ? blue : orange,
      )
      l.material.opacity = 0.45
      tracks.push(l)
    }
  }
  const marks = []
  frames.forEach((f, i) => {
    if (!f.mark) return
    const m = mesh(
      world,
      new T.CircleGeometry(Math.min(0.7, data.config.spacing / 2), 18),
      f.values[1] >= data.config.threshold ? 0x00aa7b : 0xef533c,
    )
    m.position.set(f.b[0], 0.09, f.b[1])
    m.rotation.x = -Math.PI / 2
    marks.push([m, i])
  })
  let lastIndex = -1
  const draw = () => {
    const dt =
      index === lastIndex + 1 && index ? Math.min(0.2, frames[index].time - frames[lastIndex].time) : 0
    lastIndex = index
    const f = frames[index]
    if (mode === '跟随') {
      const target = vector(f.b)
      camera.position.add(target.clone().sub(controls.target))
      controls.target.copy(target)
      camera.lookAt(target)
    }
    camera.updateMatrixWorld()
    models.forEach((m, i) => {
      const p = f[keys[i]],
        el = labels[i]
      el.hidden = !p
      if (!m) return
      m.holder.visible = !!p
      if (m.robot) m.robot.root.visible = !!p
      if (!p) return
      const [x, y, z, height] = p
      const target = i ? (f.r && i === 1 ? f.r : f.a) : f.r || f.b
      const heading = Math.atan2(target[1] - y, target[0] - x) + (i ? 0 : ((f.angle || 0) * Math.PI) / 180)
      const prev = frames[index - 1],
        next = frames[index + 1]
      const before = prev?.stage === f.stage ? prev[keys[i]] : p,
        after = next?.stage === f.stage ? next[keys[i]] : p
      const moving = before[0] !== after[0] || before[1] !== after[1]
      const yaw = moving
        ? (Math.atan2(after[1] - before[1], after[0] - before[0]) * 180) / Math.PI + (i ? 0 : f.yaw || 0)
        : 0
      m.robot?.applyTelemetry(
        {
          terminal_id: m.robot.root.name,
          battery_pct: 100,
          task_state: 'IDLE',
          pose: { x, y, z, yaw, pitch: i ? f.tilt || 0 : 0 },
          speed_mps: moving ? data.config.speed : 0,
          extra: {
            gimbal_yaw: (heading * 180) / Math.PI - yaw,
            lift_height: height,
            posture: f.crouch ? 'CROUCH' : f.tilt ? 'TILT_15' : 'STAND',
          },
        },
        dt,
      )
      m.holder.position.set(x, z, y)
      m.pole.scale.y = height
      m.pole.position.y = height / 2
      m.head.position.y = height
      m.radio.position.y = m.robot?.beamAnchor ? 0.62 : Math.max(0.14, height - 0.28)
      m.arrow.position.y = height
      m.arrow.setDirection(new T.Vector3(Math.cos(heading), 0, Math.sin(heading)))
      m.arrow.setLength(Math.max(0.55, Math.min(8, camera.position.distanceTo(controls.target) * 0.08)))
      const q = vector(p).project(camera)
      el.hidden = q.z > 1 || q.z < -1
      el.style.left = (q.x + 1) * 50 + '%'
      el.style.top = (1 - q.y) * 50 + '%'
    })
    panel.visible = !!f.panel
    panel.material.color.setHex([0, 0x77c9ea, 0x9c968d, 0xc79253][f.panel || 0])
    const path = [f.a, f.r || f.b, f.b].map(vector)
    path.forEach((v, i) => beam.geometry.attributes.position.setXYZ(i, v.x, v.y, v.z))
    beam.frustumCulled = false
    beam.geometry.attributes.position.needsUpdate = true
    beam.material.color.setHex(f.loss ? 0xe25028 : 0x009984)
    const start = data.stages[f.stage].start
    tracks.forEach((l) => l.geometry.setDrawRange(start, index - start + 1))
    marks.forEach(
      ([m, i]) => (m.visible = i <= index && data.stages[frames[i].stage].run === data.stages[f.stage].run),
    )
    renderer.render(world, camera)
    const focus = data.id === 'S03-01' ? 'a' : 'b'
    const w = Math.min(195, Math.floor(host.clientWidth * 0.31)),
      y = Math.round(w / 1.5)
    inset.hidden = mode !== '总览' || Math.max(size.x, size.z) < 45 || w < 105 || f[focus][4] === '架'
    if (!inset.hidden) {
      const q = vector(f[focus])
      q.y = f[focus][2] + 0.68
      closeup.position.copy(q).add(new T.Vector3(2.3, 1.6, 2.6))
      closeup.lookAt(q)
      renderer.setScissorTest(true)
      const x = vector(f.b).project(camera).x < 0 ? host.clientWidth - w - 10 : 10
      inset.style.left = x + 'px'
      renderer.setScissor(x, 10, w, y)
      renderer.setViewport(x, 10, w, y)
      renderer.render(world, closeup)
      renderer.setScissorTest(false)
      renderer.setViewport(0, 0, host.clientWidth, host.clientHeight)
      inset.style.width = w + 'px'
      inset.style.height = y + 'px'
      inset.textContent = focus === 'a' ? '发射端近景' : '接收端近景'
    }
  }
  const fit = (name) => {
    mode = name
    const d = Math.max(5, (1.65 * (size.x + 2)) / camera.aspect, 1.65 * (size.z + size.y + 2))
    const pos = name === '跟随' ? vector(frames[index].b) : center
    controls.target.copy(pos)
    camera.position
      .copy(pos)
      .add(
        name === '跟随'
          ? new T.Vector3(3, 4, 6)
          : new T.Vector3(0, name === '俯视' ? d : d * 0.84, name === '俯视' ? 0.001 : d * 0.55),
      )
    controls.update()
    draw()
  }
  const resize = () => {
    if (!host.clientWidth || !host.clientHeight) return
    renderer.setSize(host.clientWidth, host.clientHeight)
    camera.aspect = host.clientWidth / host.clientHeight
    camera.updateProjectionMatrix()
    fit(mode)
  }
  const observer = new ResizeObserver(resize)
  observer.observe(host)
  resize()
  let disposed = false
  for (const m of models)
    m?.robot?.chassisReady?.then((ready) => {
      if (ready && !disposed) draw()
    })
  controls.addEventListener('change', draw)
  let down
  function start(e) {
    down = [e.clientX, e.clientY]
  }
  function pick(e) {
    if (e.button !== 0 || !down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return
    down = null
    const rect = host.getBoundingClientRect()
    const ray = new T.Raycaster()
    ray.setFromCamera(
      {
        x: ((e.clientX - rect.left) * 2) / rect.width - 1,
        y: 1 - ((e.clientY - rect.top) * 2) / rect.height,
      },
      camera,
    )
    const roots = models
      .filter((m) => m?.holder.visible)
      .flatMap((m) => [m.holder, m.robot?.root].filter(Boolean))
    for (const hit of ray.intersectObjects(roots, true)) {
      if (!hit.object.isMesh || !hit.object.visible) continue
      let node = hit.object
      while (node && node.visible && !node.userData.device) node = node.parent
      if (!node?.visible) continue
      if (node) {
        openDevice(node.userData.device)
        break
      }
    }
  }
  renderer.domElement.addEventListener('pointerdown', start)
  renderer.domElement.addEventListener('pointerup', pick)
  return {
    fit,
    show(i) {
      index = i
      draw()
    },
    dispose() {
      disposed = true
      renderer.domElement.removeEventListener('pointerdown', start)
      renderer.domElement.removeEventListener('pointerup', pick)
      observer.disconnect()
      controls.dispose()
      disposeGroup(world)
      disposeSceneTextures(textures)
      renderer.dispose()
      renderer.forceContextLoss()
      renderer.domElement.remove()
    },
  }
}

export default function Stage({ scene, data, index }) {
  const host = useRef(),
    view = useRef()
  const [error, setError] = useState('')
  useEffect(() => {
    try {
      setError('')
      view.current = build(host.current, scene, data, host.current.querySelectorAll('span'))
      return () => {
        view.current.dispose()
        view.current = null
      }
    } catch (e) {
      console.error(e)
      setError('三维画面加载失败，请检查 WebGL 支持。')
    }
  }, [scene, data])
  useEffect(() => view.current?.show(index), [index, data])
  return (
    <div className="ec-stage" ref={host}>
      {['tx', 'rx', 'relay'].map((key) => (
        <span
          key={key}
          hidden
          style={{ pointerEvents: 'auto', cursor: 'pointer' }}
          title="点击配置 B210"
          onClick={() => openDevice(key)}
        />
      ))}
      <small hidden />
      <div>
        {['总览', '俯视', '跟随'].map((x) => (
          <button key={x} onClick={() => view.current?.fit(x)}>
            {x}
          </button>
        ))}
      </div>
      {error && <p>{error}</p>}
    </div>
  )
}
