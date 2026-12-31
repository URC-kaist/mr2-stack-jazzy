import * as T from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'

const $ = selector => document.querySelector(selector)
const attr = (node, key) => node.getAttribute(key)
const vec = (node, key) => new T.Vector3(...(node?.getAttribute(key) || '0 0 0').split(/\s+/).map(Number))
const rad = T.MathUtils.degToRad
const controls = [
  ['J2', '어깨', -45, 70, 10],
  ['J3', '팔꿈치', 45, 180, 95],
  ['J4', '손목 굽힘', -90, 90, -15],
  ['J5', '손목 회전', -180, 0, -78],
  ['J6', '그리퍼 개방', 0, 90, 25],
]

function place(obj, node) {
  const origin = node.querySelector('origin')
  obj.position.copy(vec(origin, 'xyz'))
  const r = vec(origin, 'rpy')
  obj.rotation.set(r.x, r.y, r.z, 'ZYX')
}

async function loadArm(scene) {
  const { urdf, meshes } = JSON.parse($('#data').textContent)
  const xml = new DOMParser().parseFromString(urdf, 'application/xml')
  const links = {}, joints = [], fingers = []
  const loader = new STLLoader()
  const cache = new Map()
  const limit = xml.querySelector('joint[name="J1"] limit')
  controls.unshift(['J1', '좌우 이동', Number(attr(limit, 'lower')) * 1000, Number(attr(limit, 'upper')) * 1000, 0])
  async function geometry(visual) {
    const box = visual.querySelector('box')
    if (box) return new T.BoxGeometry(...vec(box, 'size').toArray())
    const cyl = visual.querySelector('cylinder')
    if (cyl) {
      const radius = Number(attr(cyl, 'radius'))
      return new T.CylinderGeometry(radius, radius, Number(attr(cyl, 'length')), 32).rotateX(Math.PI / 2)
    }
    const file = attr(visual.querySelector('mesh'), 'filename').split('/2027/')[1]
    if (!cache.has(file)) {
      const bytes = Uint8Array.from(atob(meshes[file]), c => c.charCodeAt(0))
      const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))
      const geo = loader.parse(await new Response(stream).arrayBuffer())
      geo.computeVertexNormals()
      geo.computeBoundingBox()
      cache.set(file, geo)
    }
    return cache.get(file)
  }
  for (const link of xml.querySelectorAll('link')) {
    const name = attr(link, 'name')
    const group = links[name] = new T.Group()
    const finger = name.endsWith('_finger')
    const colors = { arm_base_link: 0x31475b, wrist_pitch_link: 0x50677b, gripper_link: 0x324a60,
      link1: 0x91a5b6, link2: 0x91a5b6, gripper_crank: 0xe2903d,
      left_connecting_rod: 0xe2903d, right_connecting_rod: 0xe2903d }
    const visuals = new T.Group()
    group.add(visuals)
    for (const visual of link.querySelectorAll('visual')) {
      const geo = await geometry(visual)
      const rgba = attr(visual.querySelector('color'), 'rgba').split(/\s+/).map(Number)
      const color = finger ? 0x008e87 : colors[name] ?? new T.Color().fromArray(rgba).convertSRGBToLinear()
      const tire = attr(visual.querySelector('material'), 'name') === 'tire'
      const body = new T.Mesh(geo, new T.MeshStandardMaterial({
        color, metalness: tire ? 0.05 : 0.47, roughness: tire ? 0.85 : 0.42,
      }))
      place(body, visual)
      visuals.add(body)
      if (finger) body.add(new T.LineSegments(new T.EdgesGeometry(geo, 35),
        new T.LineBasicMaterial({ color: 0x063839, transparent: true, opacity: 0.55 })))
    }
    if (!finger) continue
    fingers.push(group)
    const boxes = new T.Group()
    for (const c of link.querySelectorAll('collision')) {
      const size = vec(c.querySelector('box'), 'size')
      const box = new T.Mesh(new T.BoxGeometry(...size.toArray()),
        new T.MeshStandardMaterial({ color: 0xf59b39 }))
      place(box, c)
      box.add(new T.LineSegments(new T.EdgesGeometry(box.geometry),
        new T.LineBasicMaterial({ color: 0x754119 })))
      boxes.add(box)
    }
    boxes.visible = false
    group.add(boxes)
    $('#collision').addEventListener('change', () => {
      boxes.visible = $('#collision').checked
      visuals.visible = !boxes.visible
    })
  }
  for (const node of xml.querySelectorAll('joint')) {
    const frame = new T.Group()
    place(frame, node)
    links[attr(node.querySelector('parent'), 'link')].add(frame)
    const child = links[attr(node.querySelector('child'), 'link')]
    frame.add(child)
    const type = attr(node, 'type')
    if (type === 'fixed') continue
    const mimic = node.querySelector('mimic')
    const axis = vec(node.querySelector('axis'), 'xyz')
    const id = mimic ? attr(mimic, 'joint') : attr(node, 'name')
    if (!controls.some(([name]) => name === id)) continue
    joints.push(values => {
      const q = mimic ? values[id] * Number(attr(mimic, 'multiplier')) + Number(attr(mimic, 'offset')) : values[id]
      if (type === 'prismatic') child.position.copy(axis).multiplyScalar(q)
      else child.quaternion.setFromAxisAngle(axis, q)
    })
  }
  scene.add(links.base_link)
  return { links, fingers, joints }
}

async function start() {
  const embedded = new URLSearchParams(location.search).has('embedded')
  if (embedded) document.documentElement.classList.add('embedded')
  const canvas = $('canvas')
  const renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: true })
  renderer.setPixelRatio(Math.min(1.6, window.devicePixelRatio))
  const scene = new T.Scene()
  scene.environmentIntensity = 0.7
  let camera, orbit
  const pmrem = new T.PMREMGenerator(renderer)
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture
  pmrem.dispose()
  const sun = new T.DirectionalLight(0xffffff, 1.9)
  sun.position.set(2, -3, 5)
  scene.add(sun, new T.HemisphereLight(0xf4faff, 0xbdc5d1, 0.8))
  const grid = new T.GridHelper(4, 40, 0x8ca2b6, 0xb2c1ce)
  grid.material.transparent = true
  grid.material.opacity = 0.35
  grid.rotation.x = Math.PI / 2
  grid.position.z = -0.453
  scene.add(grid)
  const { links, fingers, joints } = await loadArm(scene)
  // Slider changes and OrbitControls may both request the same frame.
  let pending = false
  function render() {
    if (pending) return
    pending = true
    requestAnimationFrame(() => {
      pending = false
      renderer.render(scene, camera)
    })
  }
  let mode = 0
  const grip = links.gripper_link
  const tabs = [...document.querySelectorAll('nav button')]
  function frame(index) {
    mode = index
    tabs.forEach((button, i) => button.setAttribute('aria-pressed', String(i === mode)))
    grid.visible = mode === 0
    for (const [name, link] of Object.entries(links)) {
      if (!fingers.includes(link) && link.children.length) link.children[0].visible = mode !== 2
    }
    const rot = grip.getWorldQuaternion(new T.Quaternion())
    const bounds = new T.Box3().setFromObject(links.base_link)
    const target = mode === 0 ? bounds.getCenter(new T.Vector3()) :
      grip.localToWorld(new T.Vector3(0, 0, mode === 1 ? 0.111 : 0.18))
    if (mode === 3) links.arm_rail.getWorldPosition(target).add(new T.Vector3(0, 0, 0.07))
    if (embedded) links.arm_rail.getWorldPosition(target).add(new T.Vector3(0.50, 0, 0.32))
    const dir = embedded ? new T.Vector3(0.5, -1, 0.26) : mode === 3 ? new T.Vector3(1, -0.28, 0.45) :
      mode === 0 ? new T.Vector3(0.72, -1, 0.46) :
      new T.Vector3(...(mode === 1 ? [1, 0.42, 0.65] : [0, 0, 1])).applyQuaternion(rot)
    const span = embedded ? 1.26 : mode === 0 ? bounds.getSize(new T.Vector3()).length() * 0.85 : mode === 3 ? 0.54 : 0.365
    orbit?.dispose()
    const aspect = canvas.clientWidth / canvas.clientHeight
    renderer.clippingPlanes = []
    if (mode === 2) {
      const half = (0.05 + fingers[1].position.y) / Math.min(1, aspect)
      camera = new T.OrthographicCamera(-half * aspect, half * aspect, half, -half, 0.001, 40)
      camera.up.set(0, 1, 0).applyQuaternion(rot)
      // Only show the distal section. Otherwise the carriage hides the gap.
      renderer.clippingPlanes = [
        new T.Plane(new T.Vector3(0, 0, 1), -0.15).applyMatrix4(grip.matrixWorld),
      ]
    } else {
      camera = new T.PerspectiveCamera(32, aspect, 0.001, 40)
      camera.up.set(0, 0, 1)
    }
    const distance = mode === 2 ? 0.3 : span / (2 * Math.tan(rad(camera.fov / 2)) * Math.min(1, camera.aspect))
    camera.position.copy(target).addScaledVector(dir.normalize(), distance)
    orbit = new OrbitControls(camera, canvas)
    orbit.minDistance = 0.01
    orbit.maxDistance = 8
    orbit.addEventListener('change', render)
    orbit.target.copy(target)
    orbit.update()
    render()
  }
  const values = {}
  function pose(reset = false, fit = false) {
    for (const [id, , , , initial] of controls) {
      const input = document.getElementById(id)
      if (reset) input.value = initial
      const linear = id === 'J1'
      values[id] = linear ? Number(input.value) / 1000 : rad(Number(input.value))
      input.previousElementSibling.querySelector('output').textContent = input.value + (linear ? ' mm' : '°')
    }
    joints.forEach(move => move(values))
    scene.updateMatrixWorld()
    const rail = side => grip.worldToLocal(links[side + '_finger'].localToWorld(
      new T.Vector3(0, (side === 'left' ? 1 : -1) * 0.0105, 0.1))).y
    $('#gap output').textContent = ((rail('right') - rail('left')) * 1000).toFixed(1) + ' mm'
    const height = (links.tool0.getWorldPosition(new T.Vector3()).z - grid.position.z) * 1000
    $('#height output').textContent = height.toFixed(1) + ' mm'
    $('#height output').classList.toggle('below', height < 0)
    if (reset || fit) frame(0)
    else if (mode !== 0) frame(mode)
    else render()
  }
  for (const [id, title, min, max] of controls) {
    $('#joints').insertAdjacentHTML('beforeend', `<div>
      <label for="${id}"><span>${id}</span>${title}<output></output></label>
      <input type="range" min="${min}" max="${max}" id="${id}"></div>`)
    document.getElementById(id).oninput = () => pose()
  }
  // This is a viewer preset, not an actuator command. Keep J1 and jaw opening.
  function approachGround() {
    $('#J2').value = 65
    $('#J3').value = 90
    $('#J4').value = 25
    $('#J5').value = 0
    pose(false, true)
  }
  $('#ground').onclick = approachGround
  $('#reset').onclick = () => pose(true)
  $('#collision').addEventListener('change', render)
  tabs.forEach((button, i) => { button.onclick = () => frame(i) })
  function resize() {
    renderer.setSize(canvas.clientWidth, canvas.clientHeight, false)
    frame(mode)
  }
  $('#load').remove()
  renderer.setSize(canvas.clientWidth, canvas.clientHeight, false)
  if (embedded) {
    window.addEventListener('message', event => {
      if (event.source !== parent || event.origin !== location.origin) return
      if (event.data === 'reset') return frame(0)
      const q = event.data?.positions
      if (!Array.isArray(q) || q.length !== 6 || !q.every(Number.isFinite)) return
      // Compare with the last drawn pose, so small movements still accumulate.
      // Only skip WebGL work below 0.05 mm on the rail or 0.0002 rad in rotation.
      if (q.every((v, i) => Math.abs(v - values['J' + (i + 1)]) < (i ? 0.0002 : 0.00005))) return
      q.forEach((v, i) => { values['J' + (i + 1)] = v })
      joints.forEach(move => move(values))
      scene.updateMatrixWorld()
      if (!canvas.hasAttribute('data-live')) frame(0)
      canvas.dataset.live = 'true'
      render()
    })
    parent.postMessage('arm-ready', location.origin)
  } else pose(true)
  if (!embedded && location.hash === '#ground') approachGround()
  window.addEventListener('resize', resize)
}

start().catch(error => {
  console.error(error)
  if ($('#load')) $('#load').textContent = '모델을 열 수 없어. WebGL 2 지원을 확인해 줘. ' + error.message
})
