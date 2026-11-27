'use strict';
// WebGL renderer for CAD and MJCF STL visuals. No external CDN or packages.
class RobotView {
  constructor(canvas) {
    this.canvas = canvas; this.yaw = -.65; this.pitch = -.1; this.zoom = 1;
    this.meshes = new Map(); this.model = null; this.loading = null;
    this.gl = canvas.getContext('webgl', {antialias: true, alpha: true});
    if (!this.gl) { document.getElementById('modelLoading').textContent = '浏览器未提供 WebGL'; return; }
    const gl = this.gl;
    const compile = (type, source) => { const s = gl.createShader(type); gl.shaderSource(s, source); gl.compileShader(s); if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(s)); return s; };
    const vertex = compile(gl.VERTEX_SHADER, `attribute vec3 position;attribute vec3 normal;uniform vec3 offset;uniform vec4 quaternion;uniform vec3 meshScale;uniform vec2 viewport;uniform vec2 view;uniform float zoom;varying vec3 n;vec3 rot(vec4 q,vec3 v){return v+2.0*cross(q.yzw,cross(q.yzw,v)+q.x*v);}vec3 camera(vec3 p){float c=cos(view.x),s=sin(view.x);vec3 t=vec3(c*p.x-s*p.y,s*p.x+c*p.y,p.z);float cp=cos(view.y),sp=sin(view.y);return vec3(t.x,cp*t.z-sp*t.y,sp*t.z+cp*t.y);}void main(){vec3 p=rot(quaternion,position*meshScale)+offset; p.z-=0.005;vec3 v=camera(p);float scale=5.3*zoom;gl_Position=vec4(v.x*scale*viewport.y/viewport.x,v.y*scale,-v.z*1.5,1.0);n=camera(rot(quaternion,normal));}`);
    const fragment = compile(gl.FRAGMENT_SHADER, `precision mediump float;uniform vec4 color;varying vec3 n;void main(){float light=0.55+0.35*abs(dot(normalize(n),normalize(vec3(-0.4,0.7,0.9))));gl_FragColor=vec4(color.rgb*light,color.a);}`);
    this.program = gl.createProgram(); gl.attachShader(this.program, vertex); gl.attachShader(this.program, fragment); gl.linkProgram(this.program);
    if (!gl.getProgramParameter(this.program, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(this.program));
    this.locations = {};
    for (const name of ['offset', 'quaternion', 'meshScale', 'viewport', 'view', 'zoom', 'color']) this.locations[name] = gl.getUniformLocation(this.program, name);
    this.position = gl.getAttribLocation(this.program, 'position'); this.normal = gl.getAttribLocation(this.program, 'normal');
    gl.enable(gl.DEPTH_TEST); gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    new ResizeObserver(() => this.draw()).observe(canvas);
    let drag = null;
    canvas.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
    canvas.addEventListener('pointermove', e => { if (!drag) return; this.yaw += (e.clientX-drag[0])*.01; this.pitch = Math.max(-1.4, Math.min(1.4, this.pitch+(e.clientY-drag[1])*.01)); drag = [e.clientX, e.clientY]; this.draw(); });
    canvas.addEventListener('pointerup', () => { drag = null; });
    canvas.addEventListener('pointercancel', () => { drag = null; });
    canvas.addEventListener('wheel', e => { e.preventDefault(); this.zoom = Math.max(.6, Math.min(2., this.zoom*Math.exp(-e.deltaY*.001))); this.draw(); }, {passive: false});
    canvas.addEventListener('dblclick', () => this.reset());
  }
  reset(view = 'orbit') {
    const cad = Boolean(this.model?.cad_source);
    const orbitYaw = cad ? .84 : -.65;
    this.yaw = view === 'front' ? Math.PI/2 : view === 'side' ? 0 : orbitYaw;
    this.pitch = view === 'orbit' ? (cad ? .23 : -.1) : 0;
    this.zoom = 1.;
    this.draw();
  }
  async setModel(model) {
    if (!model || !this.gl || this.loading === model.sha256) return;
    this.loading = model.sha256; this.model = model;
    if (model.cad_source) this.reset();
    const text = document.getElementById('modelLoading'); text.hidden = false;
    try {
      const entries = Object.entries(model.meshes || {}); let count = 0;
      await Promise.all(entries.map(async ([name, item]) => {
        const response = await fetch(item.url); if (!response.ok) throw Error(`模型读取失败: ${name}`);
        const data = new DataView(await response.arrayBuffer());
        if (data.byteLength < 84) throw Error('STL 数据过短');
        const n = data.getUint32(80, true);
        if (n > 1000000 || 84+n*50 > data.byteLength) throw Error('STL 格式不支持');
        const vertices = new Float32Array(n*18);
        for (let triangle=0; triangle<n; triangle++) {
          const base = 84+triangle*50, normal = [0, 1, 2].map(i => data.getFloat32(base+i*4, true));
          for (let v=0; v<3; v++) { const offset = triangle*18+v*6; for (let i=0; i<3; i++) { vertices[offset+i] = data.getFloat32(base+12+v*12+i*4, true); vertices[offset+3+i] = normal[i]; } }
        }
        const gl = this.gl, buffer = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, buffer); gl.bufferData(gl.ARRAY_BUFFER, vertices, gl.STATIC_DRAW);
        this.meshes.set(name, {buffer, count: n*3}); text.textContent = `加载模型 ${++count} / ${entries.length}`; this.draw();
      }));
      text.hidden = true;
    } catch (error) { text.textContent = error.message; }
  }
  draw() {
    const gl = this.gl, canvas = this.canvas; if (!gl) return;
    const width = Math.round(canvas.clientWidth*Math.min(devicePixelRatio, 2)), height = Math.round(canvas.clientHeight*Math.min(devicePixelRatio, 2));
    if (!width || !height) return;
    if (canvas.width !== width || canvas.height !== height) { canvas.width = width; canvas.height = height; }
    gl.viewport(0, 0, width, height); gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
    if (!this.model) return;
    gl.useProgram(this.program); const l = this.locations;
    gl.uniform2f(l.viewport, width, height); gl.uniform2f(l.view, this.yaw, this.pitch); gl.uniform1f(l.zoom, this.zoom);
    for (const visual of this.model.visuals || []) {
      const mesh = this.meshes.get(visual.mesh); if (!mesh) continue;
      gl.bindBuffer(gl.ARRAY_BUFFER, mesh.buffer); gl.enableVertexAttribArray(this.position); gl.enableVertexAttribArray(this.normal);
      gl.vertexAttribPointer(this.position, 3, gl.FLOAT, false, 24, 0); gl.vertexAttribPointer(this.normal, 3, gl.FLOAT, false, 24, 12);
      gl.uniform3fv(l.offset, visual.pos); gl.uniform4fv(l.quaternion, visual.quat); gl.uniform3fv(l.meshScale, this.model.meshes[visual.mesh].scale); gl.uniform4fv(l.color, visual.color);
      gl.drawArrays(gl.TRIANGLES, 0, mesh.count);
    }
  }
}
