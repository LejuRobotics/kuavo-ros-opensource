"use strict";

// Kuavo 5W Quest 3 / Quest 3S WebXR rigid-body streamer.
// Coordinate system: native WebXR local-floor (+X right, +Y up, -Z forward),
// matching OpenXR LOCAL_FLOOR without extra filtering or velocity synthesis.
//
// Binary frame layout (228 bytes, little-endian):
//   0..3   : magic "KWXR" (4 bytes)
//   4      : protocol version = 1 (uint8)
//   5      : validity flags (uint8):
//              bit0 hmd_pose, bit1 hmd_vel,
//              bit2 left_pose, bit3 left_vel,
//              bit4 right_pose, bit5 right_vel
//   6..7   : button bitmask (uint16):
//              bit0 L_first_pressed (X),  bit1 L_second_pressed (Y),
//              bit2 L_first_touched (X),  bit3 L_second_touched (Y),
//              bit4 R_first_pressed (A),  bit5 R_second_pressed (B),
//              bit6 R_first_touched (A),  bit7 R_second_touched (B)
//   8..15  : frame_seq (uint64)
//   16..23 : pose_time_ns (uint64, XRFrame predicted display time in ns)
//   24..31 : send_time_ns (uint64, performance.now() monotonic clock in ns)
//   32..35 : tracking_epoch (uint32, incremented on XRReferenceSpace reset)
//   36..39 : nominal_rate_hz (float32)
//   40..195: 3 devices [hmd, left, right] x 13 float32:
//              px, py, pz, qx, qy, qz, qw, vx, vy, vz, wx, wy, wz
//  196..227: 8 float32 joysticks:
//              L_x, L_y, L_trigger, L_grip, R_x, R_y, R_trigger, R_grip

(function () {
  const FRAME_BYTES = 228;
  const MAGIC = [0x4b, 0x57, 0x58, 0x52]; // "KWXR"
  const VERSION = 1;

  const ui = {
    canvas: document.getElementById("xr-canvas"),
    overlay: document.getElementById("overlay"),
    wsBadge: document.getElementById("ws-badge"),
    xrBadge: document.getElementById("xr-badge"),
    statHz: document.getElementById("stat-hz"),
    statSeq: document.getElementById("stat-seq"),
    statEpoch: document.getElementById("stat-epoch"),
    xrMode: document.getElementById("xr-mode"),
    targetHz: document.getElementById("target-hz"),
    btnStart: document.getElementById("btn-start"),
    btnReconnect: document.getElementById("btn-reconnect"),
    btnStop: document.getElementById("btn-stop"),
    statusMsg: document.getElementById("status-msg"),
    setupPanel: document.getElementById("setup-panel"),
    hudPanel: document.getElementById("hud-panel"),
    hudWarn: document.getElementById("hud-warn"),
    hmdStatus: document.getElementById("hmd-status"),
    hmdPos: document.getElementById("hmd-pos"),
    leftStatus: document.getElementById("left-status"),
    leftPos: document.getElementById("left-pos"),
    leftJoy: document.getElementById("left-joy"),
    rightStatus: document.getElementById("right-status"),
    rightPos: document.getElementById("right-pos"),
    rightJoy: document.getElementById("right-joy"),
  };

  const buffer = new ArrayBuffer(FRAME_BYTES);
  const view = new DataView(buffer);
  const bytes = new Uint8Array(buffer);
  const floats = new Float32Array(buffer, 40, 47);

  let ws = null;
  let reconnectTimer = null;
  let session = null;
  let refSpace = null;
  let gl = null;

  let frameSeq = 0n;
  let trackingEpoch = 1;
  let nominalRateHz = 90.0;
  let lastPoseNs = 0n;
  let lastSendNs = 0n;
  let hudLastMs = 0;
  let fpsCount = 0;
  let fpsWindowStart = performance.now();
  let measuredHz = 0.0;
  let xrSupported = false;

  function setBadge(el, text, cls) {
    el.textContent = text;
    el.className = "badge " + cls;
  }

  function updateStartButton() {
    ui.btnStart.disabled = !(xrSupported && ws && ws.readyState === WebSocket.OPEN && !session);
  }

  function wsUrl() {
    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    return proto + "//" + window.location.host + "/ws";
  }

  function connectWs() {
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
    if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) {
      ws.close();
    }
    setBadge(ui.wsBadge, "WS 连接中", "badge-warn");
    ws = new WebSocket(wsUrl());
    ws.binaryType = "arraybuffer";

    ws.onopen = () => {
      setBadge(ui.wsBadge, "WS 已连接", "badge-ok");
      ui.statusMsg.textContent = xrSupported
        ? "主机已就绪，请用手柄点击“进入 WebXR 开始推流”。"
        : "WS 已连接，但当前环境不支持 WebXR。";
      updateStartButton();
    };

    ws.onclose = () => {
      setBadge(ui.wsBadge, "WS 已断开", "badge-err");
      updateStartButton();
      reconnectTimer = setTimeout(connectWs, 1000);
    };

    ws.onerror = () => {
      setBadge(ui.wsBadge, "WS 错误", "badge-err");
    };
  }

  function finite3(v) {
    return Boolean(v && Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.z));
  }

  function finite4(q) {
    if (!q || !Number.isFinite(q.x) || !Number.isFinite(q.y) || !Number.isFinite(q.z) || !Number.isFinite(q.w)) {
      return false;
    }
    const n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return Math.abs(n2 - 1.0) < 1e-4;
  }

  function writeDevice(slot, pose) {
    const base = slot * 13;
    for (let i = 0; i < 13; i++) floats[base + i] = 0.0;
    if (!pose || !pose.transform || pose.emulatedPosition) {
      return { poseValid: false, velValid: false };
    }
    const p = pose.transform.position;
    const q = pose.transform.orientation;
    if (!finite3(p) || !finite4(q)) {
      return { poseValid: false, velValid: false };
    }
    floats[base + 0] = p.x;
    floats[base + 1] = p.y;
    floats[base + 2] = p.z;
    floats[base + 3] = q.x;
    floats[base + 4] = q.y;
    floats[base + 5] = q.z;
    floats[base + 6] = q.w;

    const lv = pose.linearVelocity;
    const av = pose.angularVelocity;
    const velValid = finite3(lv) && finite3(av);
    if (velValid) {
      floats[base + 7] = lv.x;
      floats[base + 8] = lv.y;
      floats[base + 9] = lv.z;
      floats[base + 10] = av.x;
      floats[base + 11] = av.y;
      floats[base + 12] = av.z;
    }
    return { poseValid: true, velValid };
  }

  function readGamepad(source, sideOffset, bitShift) {
    const base = 39 + sideOffset * 4;
    floats[base + 0] = 0.0;
    floats[base + 1] = 0.0;
    floats[base + 2] = 0.0;
    floats[base + 3] = 0.0;
    if (!source || !source.gamepad) return 0;
    const gp = source.gamepad;
    const axes = gp.axes || [];
    const btns = gp.buttons || [];

    // W3C xr-standard (Quest Touch / Touch Plus):
    // axes[2]=thumbstick X (-1 left, +1 right),
    // axes[3]=thumbstick Y (-1 up/forward, +1 down/back) -> negate to match OVR/Unity +Y up.
    const stickX = axes.length >= 4 ? axes[2] : (axes.length >= 2 ? axes[0] : 0.0);
    const stickY = axes.length >= 4 ? -axes[3] : (axes.length >= 2 ? -axes[1] : 0.0);
    const trig = btns[0] ? btns[0].value : 0.0;
    const grip = btns[1] ? btns[1].value : 0.0;

    floats[base + 0] = Number.isFinite(stickX) ? stickX : 0.0;
    floats[base + 1] = Number.isFinite(stickY) ? stickY : 0.0;
    floats[base + 2] = Number.isFinite(trig) ? trig : 0.0;
    floats[base + 3] = Number.isFinite(grip) ? grip : 0.0;

    let bits = 0;
    if (btns[4] && btns[4].pressed) bits |= (1 << (bitShift + 0)); // X / A
    if (btns[5] && btns[5].pressed) bits |= (1 << (bitShift + 1)); // Y / B
    if (btns[4] && btns[4].touched) bits |= (1 << (bitShift + 2));
    if (btns[5] && btns[5].touched) bits |= (1 << (bitShift + 3));
    return bits;
  }

  function fmtPos(slot, valid) {
    if (!valid) return "p: --";
    const b = slot * 13;
    return `p: ${floats[b].toFixed(3)}, ${floats[b + 1].toFixed(3)}, ${floats[b + 2].toFixed(3)}`;
  }

  function fmtJoy(sideOffset, bits, shift, names) {
    const b = 39 + sideOffset * 4;
    const p1 = (bits & (1 << (shift + 0))) ? names[0] : "-";
    const p2 = (bits & (1 << (shift + 1))) ? names[1] : "-";
    return `T:${floats[b + 2].toFixed(2)} G:${floats[b + 3].toFixed(2)} Y:${floats[b + 1].toFixed(2)} [${p1}${p2}]`;
  }

  function updateHud(nowMs, hmdSt, leftSt, rightSt, buttonBits, handWarning) {
    fpsCount += 1;
    if (nowMs - fpsWindowStart >= 500) {
      measuredHz = (fpsCount * 1000.0) / (nowMs - fpsWindowStart);
      fpsCount = 0;
      fpsWindowStart = nowMs;
    }
    if (nowMs - hudLastMs < 100) return;
    hudLastMs = nowMs;

    ui.statHz.textContent = measuredHz.toFixed(1);
    ui.statSeq.textContent = frameSeq.toString();
    ui.statEpoch.textContent = String(trackingEpoch);

    ui.hmdStatus.textContent = `POSE ${hmdSt.poseValid ? "OK" : "LOST"} · VEL ${hmdSt.velValid ? "OK" : "NO"}`;
    ui.leftStatus.textContent = `POSE ${leftSt.poseValid ? "OK" : "LOST"} · VEL ${leftSt.velValid ? "OK" : "NO"}`;
    ui.rightStatus.textContent = `POSE ${rightSt.poseValid ? "OK" : "LOST"} · VEL ${rightSt.velValid ? "OK" : "NO"}`;
    ui.hmdPos.textContent = fmtPos(0, hmdSt.poseValid);
    ui.leftPos.textContent = fmtPos(1, leftSt.poseValid);
    ui.rightPos.textContent = fmtPos(2, rightSt.poseValid);
    ui.leftJoy.textContent = fmtJoy(0, buttonBits, 0, ["X", "Y"]);
    ui.rightJoy.textContent = fmtJoy(1, buttonBits, 4, ["A", "B"]);
    ui.hudWarn.textContent = handWarning ? "检测到裸手追踪，请握持双手柄！" : "";
  }

  function onXRFrame(timeMs, frame) {
    if (!session) return;
    session.requestAnimationFrame(onXRFrame);

    // Clear transparent framebuffer for minimal GPU overhead in AR passthrough.
    const layer = session.renderState.baseLayer;
    if (gl && layer) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
      gl.clearColor(0.0, 0.0, 0.0, 0.0);
      gl.clear(gl.COLOR_BUFFER_BIT);
    }

    const viewerPose = frame.getViewerPose(refSpace);
    const hmdSt = writeDevice(0, viewerPose);

    let leftSource = null;
    let rightSource = null;
    let handWarning = false;
    for (const src of session.inputSources) {
      if (src.hand) {
        handWarning = true;
        continue;
      }
      if (!src.gripSpace) continue;
      if (src.handedness === "left") leftSource = src;
      else if (src.handedness === "right") rightSource = src;
    }

    const leftPose = leftSource ? frame.getPose(leftSource.gripSpace, refSpace) : null;
    const rightPose = rightSource ? frame.getPose(rightSource.gripSpace, refSpace) : null;
    const leftSt = writeDevice(1, leftPose);
    const rightSt = writeDevice(2, rightPose);

    let flags = 0;
    if (hmdSt.poseValid) flags |= 1 << 0;
    if (hmdSt.velValid) flags |= 1 << 1;
    if (leftSt.poseValid) flags |= 1 << 2;
    if (leftSt.velValid) flags |= 1 << 3;
    if (rightSt.poseValid) flags |= 1 << 4;
    if (rightSt.velValid) flags |= 1 << 5;

    let buttonBits = 0;
    buttonBits |= readGamepad(leftSource, 0, 0);
    buttonBits |= readGamepad(rightSource, 1, 4);

    if (typeof session.frameRate === "number" && Number.isFinite(session.frameRate) && session.frameRate > 0) {
      nominalRateHz = session.frameRate;
    }

    const poseNs = BigInt(Math.round(timeMs * 1e6));
    const sendMs = performance.now();
    const sendNs = BigInt(Math.round(sendMs * 1e6));

    // Only transmit strictly monotonic frames (matches C++ quest_rigid_monitor_node contract).
    if (poseNs > lastPoseNs && sendNs > lastSendNs && ws && ws.readyState === WebSocket.OPEN && ws.bufferedAmount < 4096) {
      frameSeq += 1n;
      lastPoseNs = poseNs;
      lastSendNs = sendNs;

      bytes[0] = MAGIC[0];
      bytes[1] = MAGIC[1];
      bytes[2] = MAGIC[2];
      bytes[3] = MAGIC[3];
      view.setUint8(4, VERSION);
      view.setUint8(5, flags);
      view.setUint16(6, buttonBits, true);
      view.setBigUint64(8, frameSeq, true);
      view.setBigUint64(16, poseNs, true);
      view.setBigUint64(24, sendNs, true);
      view.setUint32(32, trackingEpoch >>> 0, true);
      view.setFloat32(36, nominalRateHz, true);

      ws.send(buffer);
    }

    updateHud(sendMs, hmdSt, leftSt, rightSt, buttonBits, handWarning);
  }

  async function configureFrameRate(xrSession) {
    if (typeof xrSession.updateTargetFrameRate !== "function") return;
    const supported = xrSession.supportedFrameRates ? Array.from(xrSession.supportedFrameRates) : [];
    const choice = ui.targetHz.value;
    let target = null;
    if (choice === "max") {
      if (supported.length > 0) target = Math.max(...supported);
      else target = 120.0;
    } else {
      const wanted = Number(choice);
      if (supported.length === 0 || supported.includes(wanted)) target = wanted;
      else target = supported.reduce((a, b) => (Math.abs(b - wanted) < Math.abs(a - wanted) ? b : a));
    }
    if (target && Number.isFinite(target) && target > 0) {
      try {
        await xrSession.updateTargetFrameRate(target);
        nominalRateHz = target;
      } catch (err) {
        console.warn("updateTargetFrameRate failed:", err);
      }
    }
  }

  async function startXR() {
    if (!navigator.xr) {
      ui.statusMsg.textContent = "浏览器不支持 navigator.xr（请使用 HTTPS 或 USB adb reverse localhost）。";
      return;
    }
    const mode = ui.xrMode.value;
    try {
      const options = {
        requiredFeatures: ["local-floor"],
        optionalFeatures: ["dom-overlay"],
        domOverlay: { root: ui.overlay },
      };
      session = await navigator.xr.requestSession(mode, options);
      gl = ui.canvas.getContext("webgl", { xrCompatible: true, alpha: true });
      await gl.makeXRCompatible();
      session.updateRenderState({ baseLayer: new XRWebGLLayer(session, gl) });

      await configureFrameRate(session);

      refSpace = await session.requestReferenceSpace("local-floor");
      refSpace.addEventListener("reset", () => {
        trackingEpoch += 1;
      });

      session.addEventListener("end", () => {
        session = null;
        refSpace = null;
        setBadge(ui.xrBadge, "XR 已退出", "badge-muted");
        ui.setupPanel.classList.remove("hidden");
        ui.hudPanel.classList.add("hidden");
        updateStartButton();
      });

      trackingEpoch += 1;
      fpsCount = 0;
      fpsWindowStart = performance.now();
      setBadge(ui.xrBadge, `${mode} · ${Math.round(nominalRateHz)}Hz`, "badge-ok");
      ui.setupPanel.classList.add("hidden");
      ui.hudPanel.classList.remove("hidden");
      updateStartButton();

      session.requestAnimationFrame(onXRFrame);
    } catch (err) {
      session = null;
      ui.statusMsg.textContent = "启动 WebXR 失败: " + (err && err.message ? err.message : String(err));
      setBadge(ui.xrBadge, "XR 启动失败", "badge-err");
      updateStartButton();
    }
  }

  async function init() {
    ui.btnReconnect.addEventListener("click", connectWs);
    ui.btnStart.addEventListener("click", startXR);
    ui.btnStop.addEventListener("click", () => {
      if (session) session.end();
    });

    if (!navigator.xr) {
      ui.statusMsg.textContent = "未检测到 WebXR API。请用 Meta Quest Browser 通过 USB localhost 或 HTTPS 打开。";
      setBadge(ui.xrBadge, "无 WebXR", "badge-err");
    } else {
      const arOk = await navigator.xr.isSessionSupported("immersive-ar").catch(() => false);
      const vrOk = await navigator.xr.isSessionSupported("immersive-vr").catch(() => false);
      xrSupported = arOk || vrOk;
      if (!arOk && vrOk) ui.xrMode.value = "immersive-vr";
      if (!xrSupported) {
        ui.statusMsg.textContent = "当前设备不支持 immersive-ar / immersive-vr。";
        setBadge(ui.xrBadge, "不支持 XR", "badge-err");
      } else {
        setBadge(ui.xrBadge, arOk ? "支持 AR/VR" : "支持 VR", "badge-ok");
      }
    }

    connectWs();
  }

  window.addEventListener("load", init);
})();
