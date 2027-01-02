const $ = (id) => document.getElementById(id);

let state = null;
let online = false;
let cameraActive = false;
let cameraEnabled = loadStored("camera", true);
let lastMessage = null;
let messageTimer = null;

function updateCamera() {
    const wanted = cameraEnabled && !document.hidden && state !== null && state.camera;
    if (wanted && !cameraActive) {
        cameraActive = true;
        $("camera").src = "/camera.mjpg?t=" + Date.now();
    } else if (!wanted && cameraActive) {
        cameraActive = false;
        $("camera").removeAttribute("src");
    }
    $("camera-placeholder").style.display = wanted ? "none" : "flex";
    $("camera-placeholder").textContent = cameraEnabled ? "no camera stream" : "camera off";
    $("btn-camera").textContent = cameraEnabled ? "Hide camera" : "Show camera";
}

async function post(path, body) {
    try {
        await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    } catch (e) {
        showMessage("Dashboard server unreachable", false);
    }
}

function showMessage(text, ok) {
    const element = $("message");
    element.textContent = text;
    element.className = "toast" + (ok ? "" : " bad");
    clearTimeout(messageTimer);
    messageTimer = setTimeout(() => element.textContent = "", 6000);
}

function wantedLayers() {
    return [...new Set([...MapView.topics(), ...(cameraEnabled ? ["camera"] : [])])];
}

async function poll() {
    if (!document.hidden) {
        try {
            const response = await fetch("/api/state?layers=" + wantedLayers().join(","), { cache: "no-store" });
            state = await response.json();
            online = true;
            MapView.update(state);
            Charts.push(state);
            if (lastMessage !== null && state.message.id !== lastMessage) showMessage(state.message.text, state.message.ok);
            lastMessage = state.message.id;
        } catch (e) {
            online = false;
        }
        updateCamera();
        updateText();
    }
    setTimeout(poll, 100);
}

async function pollLogs() {
    if (!document.hidden) {
        try { await Logs.fetchNew(); } catch (e) { online = false; }
        Logs.draw();
    }
    setTimeout(pollLogs, 300);
}

function fmt(v, digits, unit) { return v === null || v === undefined ? "-" : v.toFixed(digits) + (unit || ""); }

function chip(id, text, kind) {
    const element = $(id);
    element.textContent = text;
    element.className = "chip " + (kind || "");
}

function updateModes() {
    const select = $("mode");
    const modes = state.modes.join();
    if (select.dataset.modes !== modes) {
        select.dataset.modes = modes;
        select.replaceChildren(...state.modes.map((name) => new Option(name.replaceAll("_", " "), name)));
    }
    select.disabled = !online || !state.modes.length;
    if (state.mode && document.activeElement !== select) select.value = state.mode;
}

function updateArming() {
    const vehicle = online && state ? state.vehicle : null;
    const button = $("btn-arm");
    const arm = vehicle !== null && !vehicle.armed;
    button.textContent = arm ? "Arm actuators" : "Disarm actuators";
    button.className = "arm " + (arm ? "enable" : "disable");
    button.disabled = !online;
    button.dataset.armed = arm;
    if (vehicle === null) chip("armed", "arming unknown", "warn");
    else chip("armed", vehicle.armed ? "ARMED" : "disarmed", vehicle.armed ? "bad" : "ok");
    const impacts = vehicle ? vehicle.impact_count : 0;
    const last = impacts ? ` · last ${fmt(vehicle.last_impact_g, 1, " g")}` : "";
    chip("impact", vehicle ? `impacts ${impacts}${last}` : "", vehicle ? (impacts ? "warn" : "") : "hidden");
}

function updateText() {
    chip("link", online ? "live" : "offline", online ? "ok" : "bad");
    updateArming();
    if (!state) return;
    chip("frame", "frame " + (state.pose ? state.frame : "-"));
    updateModes();
}

function frame() {
    MapView.draw();
    Charts.draw();
    requestAnimationFrame(frame);
}

MapView.init($("map-canvas"), (goal) => post("/api/goal", goal));
Charts.init($("charts"));
Logs.init();

$("mode").addEventListener("change", (event) => {
    post("/api/set_mode", { mode: event.target.value });
    event.target.blur();
});
$("btn-reset-map").addEventListener("click", () => {
    if (!confirm("Erase the map and build it again from here? The current goal is dropped.")) return;
    MapView.clearTrail();
    post("/api/reset_map", {});
});
$("btn-arm").addEventListener("click", (event) => post("/api/set_actuators", { armed: event.currentTarget.dataset.armed === "true" }));
document.addEventListener("visibilitychange", updateCamera);
$("btn-camera").addEventListener("click", () => {
    cameraEnabled = !cameraEnabled;
    store("camera", cameraEnabled);
    updateCamera();
});
updateCamera();

poll();
pollLogs();
frame();
