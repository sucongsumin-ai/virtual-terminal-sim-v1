export async function downloadUgvGlb(model, id) {
  const [{ GLTFExporter }, official] = await Promise.all([
    import('three/addons/exporters/GLTFExporter.js'),
    model.chassisReady,
  ]);
  const snapshot = model.root.clone();
  snapshot.position.set(0, 0, 0);
  snapshot.quaternion.identity();
  snapshot.visible = true;

  const helpers = [];
  snapshot.traverse((object) => {
    if (object.isSprite || object.userData.exportExclude) helpers.push(object);
    if (object.userData.exportWhenHidden) object.visible = true;
  });
  helpers.forEach((object) => object.removeFromParent());

  const binary = await new GLTFExporter().parseAsync(snapshot, { binary: true, onlyVisible: true });
  const url = URL.createObjectURL(new Blob([binary], { type: 'model/gltf-binary' }));
  const link = document.createElement('a');
  link.href = url;
  link.download = id + '_umr_3d.glb';
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
  return official;
}
