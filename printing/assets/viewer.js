(() => {
  "use strict";
  const parts = promiseParts;
  const $ = (s) => document.getElementById(s),
    canvas = $("orbit"),
    gl = canvas.getContext("webgl2", { antialias: true, alpha: true });
  // Keep downloads usable without WebGL, including in the offline guide.
  function printList() {
    const style = $("frame").value;
    $("viewFrame").value = style;
    for (const row of document.querySelectorAll("[data-style]"))
      row.hidden = row.dataset.style !== style;
    for (const a of document.querySelectorAll(".printList a")) {
      const dir = a.previousElementSibling;
      if (dir.textContent !== "Common/") dir.textContent = $("gap").value + "mm/";
      const path = dir.textContent + a.download;
      const safePath =
        /^(?:Common|0\.(?:10|20|30|40|50)mm)\/[A-Za-z0-9-]+\.(?:3mf|stl)$/.test(path)
          ? path
          : "Common/White.3mf";
      const file = window.plateFiles?.[path];
      const safeFile =
        typeof file === "string" &&
        /^data:application\/octet-stream;base64,[A-Za-z0-9+/]*={0,2}$/.test(file);
      a.href = safeFile ? file : "FDM/" + safePath;
    }
    $("fallback").querySelector("img").src = document.querySelector(
      style === "steer" ? "#colors figure:first-child img" : "#colors figure:last-child img"
    ).src;
    if (!gl) return;
    $("part").value = "";
    for (const option of $("part").options)
      if (["11", "12"].includes(option.value)) option.disabled = style === "straight";
    for (const el of document.querySelectorAll(".angles, [data-pose]"))
      el.hidden = style === "straight";
  }
  $("gap").onchange = printList;
  $("frame").onchange = $("viewFrame").onchange = (event) => {
    $("frame").value = event.target.value;
    printList();
    if (gl) draw();
  };
  printList();
  if (!gl) {
    $("fallback").hidden = false;
    $("canvasWrap").hidden = true;
    return;
  }
  function shader(type, code) {
    let s = gl.createShader(type);
    gl.shaderSource(s, code);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(s));
    return s;
  }
  let program = gl.createProgram();
  gl.attachShader(
    program,
    shader(
      gl.VERTEX_SHADER,
      `#version 300 es
 layout(location=0) in vec3 pos;
 uniform vec3 camera,up,right,center,delta,pivot;
 uniform vec2 size;
 uniform vec3 turn;
 out vec3 pt;
 vec3 ry(vec3 p,float a){float c=cos(a),s=sin(a);return vec3(c*p.x+s*p.z,p.y,-s*p.x+c*p.z);}
 vec3 rz(vec3 p,float a){float c=cos(a),s=sin(a);return vec3(c*p.x-s*p.y,s*p.x+c*p.y,p.z);}
 vec3 rx(vec3 p,float a){float c=cos(a),s=sin(a);return vec3(p.x,c*p.y-s*p.z,s*p.y+c*p.z);}
 void main(){
   vec3 p=pos*.01-pivot;
   pt=rz(ry(rx(p,turn.x),turn.y),turn.z)+pivot+delta;
   vec3 q=pt-center;
   gl_Position=vec4(vec2(dot(q,right),dot(q,up))*2./size,-dot(q,camera)/630.,1.);
 }`,
    ),
  );
  gl.attachShader(
    program,
    shader(
      gl.FRAGMENT_SHADER,
      `#version 300 es
 precision highp float;
 uniform vec3 color,camera;
 in vec3 pt;
 out vec4 pixel;
 void main(){
   vec3 n=normalize(cross(dFdx(pt),dFdy(pt)));
   float L=.34+.45*max(dot(n,normalize(vec3(.5,-.5,1.))),0.)+.2*max(dot(n,normalize(vec3(-.5,.2,.8))),0.)+.12*dot(n,camera);
   pixel=vec4(pow(color*L,vec3(.62)),1.);
 }`,
    ),
  );
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);
  const names = ["camera", "up", "right", "center", "size", "delta", "pivot", "turn", "color"];
  const loc = Object.fromEntries(names.map((n) => [n, gl.getUniformLocation(program, n)]));
  function vec(n, v) {
    gl.uniform3fv(loc[n], v);
  }
  function bits(s) {
    return Uint8Array.from(atob(s), (c) => c.charCodeAt(0)).buffer;
  }
  for (const p of parts) {
    p.obj = gl.createVertexArray();
    gl.bindVertexArray(p.obj);
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
    gl.bufferData(gl.ARRAY_BUFFER, new Int16Array(bits(p.v)), gl.STATIC_DRAW);
    gl.vertexAttribPointer(0, 3, gl.SHORT, false, 0, 0);
    gl.enableVertexAttribArray(0);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer());
    const faces = new Uint16Array(bits(p.f));
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, faces, gl.STATIC_DRAW);
    p.n = faces.length;
  }
  gl.enable(gl.DEPTH_TEST);
  gl.clearColor(0, 0, 0, 0);
  let az = -1.02,
    el = 0.47,
    zoom = 1;
  const rad = Math.PI / 180;
  const corners = $("FL") ? ["FL", "FR", "RL", "RR"] : [];
  function preset(mode) {
    // Yaw is positive to the rover's left. All four tangents share a
    // center of rotation on the fixed middle axle (x = -7.4 mm).
    const center = { left: 164, right: -164, pivot: 0 }[mode];
    for (const id of corners) {
      const x = id[0] === "F" ? 91.2 : -97;
      const y = id[1] === "L" ? 88.4 : -88.4;
      $(id).value = mode === "straight" ? 0 : Math.round(Math.atan((x + 7.4) / (center - y)) / rad);
    }
    for (const el of document.querySelectorAll("[data-pose]"))
      el.setAttribute("aria-pressed", String(el.dataset.pose === mode));
  }
  for (const btn of document.querySelectorAll("[data-pose]"))
    btn.onclick = () => {
      preset(btn.dataset.pose);
      $("explode").value = 0;
      draw();
    };
  for (const id of corners)
    $(id).addEventListener("input", () => {
      for (const el of document.querySelectorAll("[data-pose]"))
        el.setAttribute("aria-pressed", "false");
    });
  if (corners.length) {
    preset("pivot");
    $("above").onclick = () => {
      az = -Math.PI / 2;
      el = 1.569;
      zoom = 1;
      draw();
    };
    $("angle").onclick = () => {
      az = -1.02;
      el = 0.47;
      zoom = 1;
      draw();
    };
  }
  function draw() {
    let scale = Math.min(devicePixelRatio, 2);
    let w = Math.round(canvas.clientWidth * scale),
      h = Math.round(canvas.clientHeight * scale);
    if (!h || !w) return;
    if (canvas.width != w || canvas.height != h) {
      canvas.width = w;
      canvas.height = h;
    }
    gl.viewport(0, 0, w, h);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    let c = Math.cos(az),
      s = Math.sin(az),
      v = Math.cos(el),
      t = Math.sin(el);
    vec("camera", [v * c, v * s, t]);
    vec("up", [-c * t, -s * t, v]);
    vec("right", [-s, c, 0]);
    let e = +$("explode").value / 100,
      a = +$("pitch").value,
      r = +$("spin").value,
      y = +$("yaw").value;
    let focus = $("part").value;
    let span = Math.max(((382 + 171 * e) * h) / w, 282 + 90 * e + (42 * a) / 90) / zoom;
    if (corners.length) span = Math.max(span, (270 + 132 * Math.sin(Math.abs(el)) + 155 * e) / zoom);
    gl.uniform2f(loc.size, (span * w) / h, span);
    vec("center", [-5, 0, 67 + 12 * e + (26 * a) / 90]);
    for (const p of parts) {
      if (p.frame !== "both" && p.frame !== $("frame").value) continue;
      let rot = [0, 0, 0];
      if (p.j === "mast") rot[2] = y * rad;
      if (p.j === "wheel") rot[1] = r * rad;
      if (p.j === "drill") rot[0] = r * rad * 2;
      if (p.j === "rail" || p.j === "drill") rot[1] = a * rad;
      if (p.corner) rot[2] = +$(p.corner).value * rad;
      vec("turn", rot);
      vec("pivot", p.p);
      const delta = p.e.map((n) => e * n);
      // Pull corner wheels off along their steered axles in the exploded view.
      if (p.corner && p.id === "05") {
        const travel = e * 39 * Math.sign(p.p[1]);
        delta[0] -= travel * Math.sin(rot[2]);
        delta[1] += travel * (Math.cos(rot[2]) - 1);
      }
      vec("delta", delta);
      vec("color", focus ? (focus === p.id ? [1, 0.33, 0.045] : [0.235, 0.296, 0.382]) : p.c);
      gl.bindVertexArray(p.obj);
      gl.drawElements(gl.TRIANGLES, p.n, gl.UNSIGNED_SHORT, 0);
    }
    for (let i of ["explode", "pitch", "spin", "yaw", ...corners])
      $(i + "Out").textContent = $(i).value + (i === "explode" ? "%" : "°");
  }
  let start = null;
  canvas.addEventListener("pointerdown", (ev) => {
    start = [ev.clientX, ev.clientY, az, el];
    canvas.setPointerCapture(ev.pointerId);
  });
  canvas.addEventListener("pointermove", (ev) => {
    if (start) {
      az = start[2] - (ev.clientX - start[0]) * 0.01;
      el = Math.max(-1.49, Math.min(1.49, start[3] + (ev.clientY - start[1]) * 0.01));
      draw();
    }
  });
  canvas.addEventListener("lostpointercapture", () => {
    start = null;
  });
  function magnify(d) {
    zoom = Math.max(0.6, Math.min(2.1, zoom * d));
    draw();
  }
  $("plus").onclick = () => magnify(1.13);
  $("minus").onclick = () => magnify(1 / 1.13);
  $("reset").onclick = () => {
    zoom = 1;
    az = -1.02;
    el = 0.47;
    for (let id of ["explode", "pitch", "spin", "yaw"]) $(id).value = 0;
    $("part").value = "";
    if (corners.length) preset("pivot");
    draw();
  };
  $("separate").onclick = () => {
    $("explode").value = +$("explode").value > 50 ? 0 : 100;
    draw();
  };
  $("deploy").onclick = () => {
    $("pitch").value = +$("pitch").value > 45 ? 0 : 88;
    $("explode").value = 0;
    $("yaw").value = -30;
    draw();
  };
  document
    .querySelectorAll("#canvasWrap select,#canvasWrap input")
    .forEach((a) => a.addEventListener("input", draw));
  $("canvasWrap").hidden = false;
  $("fallback").hidden = true;
  new ResizeObserver(draw).observe(canvas);
  draw();
})();
