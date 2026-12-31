// Package the assembled URDF and local Three.js into a single offline HTML file.
import { execFileSync } from 'node:child_process'
import { createRequire } from 'node:module'
import { readFileSync, writeFileSync, mkdirSync, readdirSync } from 'node:fs'
import { gzipSync } from 'node:zlib'
import { fileURLToPath } from 'node:url'

process.chdir(fileURLToPath(new URL('.', import.meta.url)))
const dashboard = new URL('../../../dashboard/package.json', import.meta.url)
const { buildSync } = createRequire(dashboard)('esbuild')
const model = '../../../rover/ros2_ws/src/mr2_rover_description/2027'
const urdf = execFileSync('xacro', [model + '/rover.urdf.xacro', 'training_arm:=2027'], {encoding: 'utf8'})
const embedded = process.argv.includes('--dashboard')
// Reduce only the live dashboard render mesh. Preserve small parts, the
// standalone viewer and all simulation/collision geometry at source resolution.
async function dashboardMesh(data) {
  if (!embedded || data.length < 300000) return data
  const { MeshoptSimplifier: opt } = await import(new URL('node_modules/meshoptimizer/index.js', dashboard))
  const { STLLoader } = await import(new URL('node_modules/three/examples/jsm/loaders/STLLoader.js', dashboard))
  await opt.ready
  const geometry = new STLLoader().parse(data.buffer.slice(data.byteOffset, data.byteOffset + data.length))
  const positions = geometry.attributes.position.array
  const indices = opt.generatePositionRemap(positions, 3)
  const [smaller] = opt.simplifySloppy(indices, positions, 3, null, 15000, 0.006)
  // Binary STL. The viewer recalculates face normals on load.
  const result = Buffer.alloc(84 + 50 * smaller.length / 3)
  result.writeUInt32LE(smaller.length / 3, 80)
  for (let i = 0; i < smaller.length; ++i) {
    const start = 96 + 50 * Math.floor(i / 3) + 12 * (i % 3)
    for (let j = 0; j < 3; ++j) result.writeFloatLE(positions[3 * smaller[i] + j], start + 4 * j)
  }
  return result
}
const meshes = {}
for (const part of ['arm', 'chassis']) {
  const dir = model + '/' + part + '/meshes/'
  for (const file of readdirSync(dir).filter(f => f.endsWith('.stl'))) {
    meshes[part + '/meshes/' + file] = gzipSync(await dashboardMesh(readFileSync(dir + file))).toString('base64')
  }
}
const { outputFiles } = buildSync({
  entryPoints: ['viewer.js'], bundle: true, minify: true, write: false, legalComments: 'inline',
  nodePaths: [fileURLToPath(new URL('node_modules', dashboard))],
})
const data = JSON.stringify({ urdf, meshes })
const license = readFileSync(new URL('node_modules/three/LICENSE', dashboard), 'utf8')
const output = embedded
  ? '../state/dashboard/arm-2027.html' : '../state/arm-2027.html'
mkdirSync('../state', { recursive: true })
writeFileSync(output, readFileSync('index.html', 'utf8')
  .replace('<!-- assets -->', () => '<script id="data" type="application/json">' + data + '</script>')
  .replace('<!-- viewer -->', () => '<!-- ' + license + ' --><script>' + outputFiles[0].text + '</script>'))
console.log(fileURLToPath(new URL(output, import.meta.url)))
