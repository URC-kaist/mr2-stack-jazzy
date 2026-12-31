import { eyeRect } from './input'

export type Image = { canvas: HTMLCanvasElement; at: number }

// Upload each decoded frame once. Draw both views synchronously, clamping
// bilinear sampling to the pixel centres on each side of the SBS seam.
export function createDisplay(gl: WebGL2RenderingContext, layer: XRWebGLLayer) {
  const program = gl.createProgram()!
  function shader(kind: number, source: string) {
    const shader = gl.createShader(kind)!
    gl.shaderSource(shader, source)
    gl.compileShader(shader)
    gl.attachShader(program, shader)
    gl.deleteShader(shader)
  }
  shader(gl.VERTEX_SHADER, `#version 300 es
    out vec2 uv;
    void main() {
      uv = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
      gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0);
    }`)
  shader(gl.FRAGMENT_SHADER, `#version 300 es
    precision highp float;
    in vec2 uv;
    uniform sampler2D image;
    uniform vec2 rangeU;
    out vec4 color;
    void main() {
      float halfPixel = 0.5 / float(textureSize(image, 0).x);
      float u = clamp(mix(rangeU.x, rangeU.y, uv.x), rangeU.x + halfPixel, rangeU.y - halfPixel);
      color = texture(image, vec2(u, uv.y));
    }`)
  gl.linkProgram(program)
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error('Unable to start VR display')
  gl.useProgram(program)
  gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, true)
  const range = gl.getUniformLocation(program, 'rangeU')
  const textures = Array.from({ length: 3 }, () => {
    const texture = gl.createTexture()
    gl.bindTexture(gl.TEXTURE_2D, texture)
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR)
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE)
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE)
    return texture
  })
  const last: Array<Image | undefined> = []
  const label = document.createElement('canvas')
  label.width = 880
  label.height = 96
  const ctx = label.getContext('2d')!
  let previous = ''
  let hud: Image

  function draw(slot: number, image: Image, eye: XRView['eye'], stereo: boolean,
                x: number, y: number, w: number, h: number) {
    const { canvas } = image
    const [offset, width] = eyeRect(canvas.width, eye, stereo)
    const scale = Math.min(w / width, h / canvas.height)
    const dw = width * scale, dh = canvas.height * scale
    gl.viewport(x + (w - dw) / 2, y + (h - dh) / 2, dw, dh)
    gl.bindTexture(gl.TEXTURE_2D, textures[slot])
    if (image !== last[slot]) {
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, canvas)
      last[slot] = image
    }
    gl.uniform2f(range, offset / canvas.width, (offset + width) / canvas.width)
    gl.drawArrays(gl.TRIANGLES, 0, 3)
  }

  return {
    close() {
      textures.forEach(t => gl.deleteTexture(t))
      gl.deleteProgram(program)
    },
    render(views: readonly XRView[], front: Image | null, wrist: Image | null,
           stereo: boolean, status: string) {
      if (status !== previous) {
        previous = status
        ctx.fillStyle = '#0b161f'
        ctx.fillRect(0, 0, label.width, label.height)
        ctx.font = 'bold 28px sans-serif'
        ctx.textAlign = 'center'
        ctx.fillStyle = '#cef8ed'
        ctx.fillText(status, 440, 39, 850)
        ctx.font = '23px sans-serif'
        ctx.fillStyle = '#cad8df'
        ctx.fillText('A  Request       B  Release       X  Mode       Y  STOP', 440, 76)
        hud = { canvas: label, at: performance.now() }
      }
      gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer)
      gl.clearColor(0.01, 0.02, 0.03, 1)
      gl.clear(gl.COLOR_BUFFER_BIT)
      for (const view of views) {
        const viewport = layer.getViewport(view)
        if (!viewport) continue
        const { x, y, width: w, height: h } = viewport
        if (front) draw(0, front, view.eye, stereo, x, y, w, h)
        if (wrist) draw(1, wrist, view.eye, false, x + w * 0.60, y + h * 0.18, w * 0.26, h * 0.2)
        draw(2, hud, view.eye, false, x + w * 0.12, y + h * 0.69, w * 0.76, h * 0.1)
      }
    },
  }
}
