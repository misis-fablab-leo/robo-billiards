(function () {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const joystick = $("joystick");
  const knob = $("knob");
  const settings = { trimL: 100, trimR: 100, expo: 150, floor: 80 };
  const phaseTime = { fire: 280, returning: 280, cooldown: 30 };
  let vector = { x: 0, y: 0 };
  let target = { left: 0, right: 0 };
  let output = { left: 0, right: 0 };
  let armed = false;
  let phase = "ready";
  let phaseSince = 0;
  let servoStart = 35;
  let servoTarget = 35;
  let lastTick = performance.now();

  const clamp = (n, low, high) => Math.max(low, Math.min(high, n));

  function wheelPWM(value, floor) {
    const magnitude = Math.min(1, Math.abs(value));
    if (magnitude <= 0.015) return 0;
    const fraction = (magnitude - 0.015) / (1 - 0.015);
    const blend = Math.min(1, fraction / 0.035);
    const duty = clamp(Math.round(floor * blend + (255 - floor) * fraction), 0, 255);
    return value > 0 ? duty : -duty;
  }

  function mix(x, y) {
    const nx = clamp(x, -1000, 1000) / 1000;
    const ny = clamp(y, -1000, 1000) / 1000;
    const radius = Math.hypot(nx, ny);
    if (radius <= 0.055) return { left: 0, right: 0 };
    const throttle = Math.pow((Math.min(radius, 1) - 0.055) / (1 - 0.055), settings.expo / 100);
    const left = ny + nx;
    const right = ny - nx;
    const peak = Math.max(Math.abs(left), Math.abs(right));
    let l = throttle * left / peak * settings.trimL / 100;
    let r = throttle * right / peak * settings.trimR / 100;
    const scale = Math.max(1, Math.abs(l), Math.abs(r));
    l /= scale;
    r /= scale;
    return { left: wheelPWM(l, settings.floor), right: wheelPWM(r, settings.floor) };
  }

  function slew(current, requested) {
    if (current === requested) return current;
    const reversing = current !== 0 && requested !== 0 && Math.sign(current) !== Math.sign(requested);
    const step = reversing || Math.abs(requested) < Math.abs(current) ? 30 : 16;
    if (reversing && Math.abs(current) <= step) return 0;
    return requested > current ? Math.min(current + step, requested) : Math.max(current - step, requested);
  }

  function setVector(x, y) {
    vector = { x: Math.round(clamp(x, -1000, 1000)), y: Math.round(clamp(y, -1000, 1000)) };
    if (armed && phase === "ready") target = mix(vector.x, vector.y);
    else target = { left: 0, right: 0 };
    render();
  }

  function setPhase(next, now) {
    phase = next;
    phaseSince = now;
    render();
  }

  function fire() {
    if (!armed || phase !== "ready") return;
    armed = false;
    target = { left: 0, right: 0 };
    output = { left: 0, right: 0 };
    servoStart = 35;
    servoTarget = 130;
    setVector(0, 0);
    setPhase("fire", performance.now());
  }

  function stop() {
    armed = false;
    target = { left: 0, right: 0 };
    output = { left: 0, right: 0 };
    setVector(0, 0);
    if (phase === "fire") {
      const now = performance.now();
      servoStart = servoAt(now);
      servoTarget = 35;
      setPhase("returning", now);
    }
    render();
  }

  function updateShot(now) {
    if (phase === "fire" && now - phaseSince >= phaseTime.fire) {
      servoStart = 130;
      servoTarget = 35;
      setPhase("returning", now);
    } else if (phase === "returning" && now - phaseSince >= phaseTime.returning) {
      servoStart = 35;
      servoTarget = 35;
      setPhase("cooldown", now);
    } else if (phase === "cooldown" && now - phaseSince >= phaseTime.cooldown) {
      setPhase("ready", now);
    }
  }

  function updateMotors(now) {
    // Apply every elapsed 5 ms controller tick. A slow or throttled display
    // therefore does not slow down the simulated PWM ramp.
    while (now - lastTick >= 5 && (output.left !== target.left || output.right !== target.right)) {
      output = { left: slew(output.left, target.left), right: slew(output.right, target.right) };
      lastTick += 5;
    }
    if (output.left === target.left && output.right === target.right && now - lastTick >= 5) lastTick = now;
  }

  function setMeter(id, value) {
    const bar = $(id + "Bar");
    const amount = Math.abs(value) / 255 * 50;
    bar.style.width = amount + "%";
    bar.style.left = value < 0 ? 50 - amount + "%" : "50%";
    $(id + "Value").textContent = String(Math.round(value));
    $(id + "Direction").textContent = value > 0 ? "ВПЕРЁД" : value < 0 ? "НАЗАД" : "СТОП";
  }

  function servoAt(now) {
    const duration = phase === "fire" ? phaseTime.fire : phaseTime.returning;
    const progress = (phase === "fire" || phase === "returning")
      ? clamp((now - phaseSince) / duration, 0, 1) : 1;
    return servoStart + (servoTarget - servoStart) * progress;
  }

  function render() {
    const now = performance.now();
    const driveReady = armed && phase === "ready";
    const firing = phase === "fire" || phase === "returning" || phase === "cooldown";
    const currentServo = servoAt(now);
    const progress = clamp((currentServo - 35) / 95, 0, 1);
    const badge = $("phaseBadge");
    badge.className = "phase-badge" + (driveReady ? " armed" : "") + (output.left || output.right ? " driving" : "") + (phase === "fire" ? " fire" : "");
    const labels = { ready: armed ? "ARMED" : "DISARMED", fire: "FIRING", returning: "RETURNING", cooldown: "COOLDOWN" };
    $("phaseLabel").textContent = labels[phase];
    $("armLed").style.background = armed ? "var(--green)" : "#687b8c";
    $("armLed").style.boxShadow = armed ? "0 0 9px var(--green)" : "none";
    $("armText").textContent = armed ? "Движение разрешено" : "Привод не вооружён";
    $("armButton").textContent = armed ? "DISARM" : "ARM";
    $("armButton").disabled = firing;
    $("fireButton").disabled = !driveReady;
    $("fireHint").textContent = phase === "ready" ? (armed ? "280 мс · один цикл" : "Сначала нажмите ARM") : phase === "fire" ? "Ударный ход" : "Механизм возвращается";
    $("shotCaption").innerHTML = phase === "fire" ? "Кий выполняет удар <span>130°</span>" : firing ? "Кий возвращается в исходное положение <span>35°</span>" : "Кий в положении покоя <span>35°</span>";
    $("servoAngle").textContent = Math.round(currentServo) + "° / " + (phase === "fire" ? "FIRE" : "REST");
    const armAngle = -60 * progress;
    $("servoArm").setAttribute("transform", "rotate(" + armAngle + " 61 42)");
    $("miniBall").setAttribute("transform", "translate(" + (phase === "fire" ? 8 * clamp((progress - 0.8) / 0.2, 0, 1) : 0) + " 0)");
    $("safetyState").textContent = firing ? "MOTOR OUTPUT ZERO" : armed ? "ARMED · READY" : "STOP READY";
    $("vector").textContent = "x " + vector.x + " · y " + vector.y;
    setMeter("left", output.left);
    setMeter("right", output.right);
    const rect = joystick.getBoundingClientRect();
    const max = Math.min(rect.width, rect.height) * 0.37;
    const dx = vector.x / 1000 * max;
    const dy = -vector.y / 1000 * max;
    knob.style.left = "calc(50% + " + dx + "px)";
    knob.style.top = "calc(50% + " + dy + "px)";
    joystick.setAttribute("aria-valuetext", "x " + vector.x + ", y " + vector.y);
  }

  function pointerVector(event) {
    if (!armed || phase !== "ready") return;
    const bounds = joystick.getBoundingClientRect();
    const radius = Math.min(bounds.width, bounds.height) * 0.41;
    let dx = event.clientX - (bounds.left + bounds.width / 2);
    let dy = event.clientY - (bounds.top + bounds.height / 2);
    const length = Math.hypot(dx, dy);
    if (length > radius) { dx *= radius / length; dy *= radius / length; }
    setVector(dx / radius * 1000, -dy / radius * 1000);
  }

  joystick.addEventListener("pointerdown", function (event) {
    if (!armed || phase !== "ready") return;
    event.preventDefault();
    joystick.setPointerCapture(event.pointerId);
    pointerVector(event);
  });
  joystick.addEventListener("pointermove", function (event) {
    if (joystick.hasPointerCapture(event.pointerId)) pointerVector(event);
  });
  joystick.addEventListener("pointerup", function (event) {
    if (joystick.hasPointerCapture(event.pointerId)) joystick.releasePointerCapture(event.pointerId);
    setVector(0, 0);
  });
  joystick.addEventListener("pointercancel", function () { setVector(0, 0); });
  joystick.addEventListener("keydown", function (event) {
    if (!armed || phase !== "ready") return;
    const delta = 180;
    const map = { ArrowUp: [0, delta], ArrowDown: [0, -delta], ArrowLeft: [-delta, 0], ArrowRight: [delta, 0] };
    if (map[event.key]) { event.preventDefault(); setVector(vector.x + map[event.key][0], vector.y + map[event.key][1]); }
    if (event.key === " " || event.key === "Escape") { event.preventDefault(); setVector(0, 0); }
  });

  $("armButton").addEventListener("click", function () {
    if (phase !== "ready") return;
    armed = !armed;
    setVector(0, 0);
    render();
  });
  $("fireButton").addEventListener("click", fire);
  $("stopButton").addEventListener("click", stop);

  [["trimL", "trimLOut", "%", "trimL"], ["trimR", "trimROut", "%", "trimR"], ["expo", "expoOut", "×", "expo"], ["floor", "floorOut", "", "floor"]].forEach(function (item) {
    const input = $(item[0]);
    input.addEventListener("input", function () {
      settings[item[3]] = Number(input.value);
      $(item[1]).textContent = item[3] === "expo" ? (Number(input.value) / 100).toFixed(2) + item[2] : input.value + item[2];
      if (armed && phase === "ready") target = mix(vector.x, vector.y);
    });
  });

  function frame(now) {
    updateShot(now);
    updateMotors(now);
    render();
    window.requestAnimationFrame(frame);
  }

  render();
  window.requestAnimationFrame(frame);
}());
