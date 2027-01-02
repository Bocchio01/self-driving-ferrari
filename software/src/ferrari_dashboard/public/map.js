const MapView = (() => {
    const LAYERS = [
        { id: "map", label: "Map", color: "#d8d8d8", topic: "map", on: true },
        { id: "local_costmap", label: "Local costmap", color: "#c800ff", topic: "local_costmap", on: false },
        { id: "global_costmap", label: "Global costmap", color: "#4f6bff", topic: "global_costmap", on: false },
        { id: "scan", label: "LiDAR", color: "#4cc9f0", topic: "scan", on: true },
        { id: "global_path", label: "Global path", color: "#ffb020", topic: "global_path", on: true },
        { id: "local_path", label: "Local path", color: "#ff7ad9", topic: "local_path", on: true },
        { id: "trajectory", label: "Desired trajectory", color: "#3ddc84", topic: "trajectory", on: true },
        { id: "trail", label: "Driven path", color: "#ff5468", on: true },
        { id: "footprint", label: "Car footprint", color: "#e4002b", on: true },
        { id: "goal", label: "Goal", color: "#ffffff", on: true },
        { id: "gridlines", label: "Grid 0.5 m", color: "#6b7383", on: true },
    ];
    const GRIDS = ["map", "global_costmap", "local_costmap"];
    const enabled = Object.fromEntries(LAYERS.map((l) => [l.id, l.on]));
    Object.assign(enabled, loadStored("layers", {}));

    let canvas, state = null, sendGoal = null;
    let tool = "move", follow = true, fitted = false, drag = null, pinch = null;
    const pointers = new Map();
    const view = { x: 0, y: 0, scale: 150 };
    const trail = [];
    const images = {};

    function init(element, onGoal) {
        canvas = element;
        sendGoal = onGoal;
        const box = document.getElementById("layers");
        for (const layer of LAYERS) {
            const button = document.createElement("button");
            button.className = "layer" + (enabled[layer.id] ? " active" : "");
            button.style.setProperty("--swatch", layer.color);
            button.append(document.createElement("i"), layer.label);
            button.addEventListener("click", () => {
                enabled[layer.id] = !enabled[layer.id];
                button.classList.toggle("active", enabled[layer.id]);
                store("layers", enabled);
            });
            box.append(button);
        }
        document.getElementById("tool-move").addEventListener("click", () => setTool("move"));
        document.getElementById("tool-goal").addEventListener("click", () => setTool("goal"));
        document.getElementById("btn-follow").addEventListener("click", () => setFollow(!follow));
        document.getElementById("btn-fit").addEventListener("click", fit);
        document.getElementById("btn-clear-trail").addEventListener("click", clearTrail);
        setFollow(true);

        canvas.addEventListener("wheel", (event) => {
            event.preventDefault();
            const [sx, sy] = point(event);
            zoom(view.scale * Math.exp(-event.deltaY * 0.0015), sx, sy, ...toWorld(sx, sy));
        }, { passive: false });
        canvas.addEventListener("pointerdown", (event) => {
            const [sx, sy] = point(event);
            pointers.set(event.pointerId, [sx, sy]);
            canvas.setPointerCapture(event.pointerId);
            if (pointers.size > 1) {
                const { distance, x, y } = fingers();
                const [wx, wy] = toWorld(x, y);
                pinch = { distance, scale: view.scale, wx, wy };
                drag = null;
                return;
            }
            const [x, y] = toWorld(sx, sy);
            drag = { tool, x, y, sx, sy, startX: sx, startY: sy, viewX: view.x, viewY: view.y };
        });
        canvas.addEventListener("pointermove", (event) => {
            if (!pointers.has(event.pointerId)) return;
            pointers.set(event.pointerId, point(event));
            if (pinch) {
                const { distance, x, y } = fingers();
                zoom(pinch.scale * distance / pinch.distance, x, y, pinch.wx, pinch.wy);
                return;
            }
            if (!drag) return;
            [drag.sx, drag.sy] = point(event);
            if (drag.tool === "move" && Math.hypot(drag.sx - drag.startX, drag.sy - drag.startY) > 3) {
                if (follow) setFollow(false);
                view.x = drag.viewX - (drag.sx - drag.startX) / view.scale;
                view.y = drag.viewY + (drag.sy - drag.startY) / view.scale;
            }
        });
        canvas.addEventListener("pointerup", (event) => {
            release(event);
            if (drag && drag.tool === "goal") {
                const dx = drag.sx - drag.startX, dy = drag.sy - drag.startY;
                const yaw = Math.hypot(dx, dy) > 8 ? Math.atan2(-dy, dx) : (state && state.pose ? state.pose.yaw : 0);
                sendGoal({ x: drag.x, y: drag.y, yaw });
                setTool("move");
            }
            drag = null;
        });
        canvas.addEventListener("pointercancel", (event) => {
            release(event);
            drag = null;
        });
    }

    function release(event) {
        pointers.delete(event.pointerId);
        if (pointers.size < 2) pinch = null;
    }

    function fingers() {
        const [a, b] = [...pointers.values()];
        return { distance: Math.max(1, Math.hypot(a[0] - b[0], a[1] - b[1])), x: (a[0] + b[0]) / 2, y: (a[1] + b[1]) / 2 };
    }

    function zoom(scale, sx, sy, wx, wy) {
        view.scale = Math.max(10, Math.min(1500, scale));
        if (follow) return;
        view.x = wx - (sx - canvas.width / 2) / view.scale;
        view.y = wy + (sy - canvas.height / 2) / view.scale;
    }

    function clearTrail() {
        trail.length = 0;
    }

    function setTool(name) {
        tool = name;
        drag = null;
        document.getElementById("tool-move").classList.toggle("active", name === "move");
        document.getElementById("tool-goal").classList.toggle("active", name === "goal");
        canvas.classList.toggle("goal", name === "goal");
    }

    function setFollow(value) {
        follow = value;
        document.getElementById("btn-follow").classList.toggle("active", value);
    }

    function fit() {
        const grid = state && state.grids.map;
        if (!grid || !canvas.width) return;
        setFollow(false);
        const c = Math.cos(grid.yaw), s = Math.sin(grid.yaw);
        view.x = grid.x + (c * grid.width - s * grid.height) / 2;
        view.y = grid.y + (s * grid.width + c * grid.height) / 2;
        view.scale = Math.min(canvas.width / grid.width, canvas.height / grid.height) * 0.95;
    }

    function topics() {
        return LAYERS.filter((l) => l.topic && enabled[l.id]).map((l) => l.topic);
    }

    function update(next) {
        if (state && state.frame !== next.frame) trail.length = 0;
        state = next;
        const p = state.pose;
        if (p) {
            const last = trail[trail.length - 1];
            if (!last || Math.hypot(p.x - last[0], p.y - last[1]) > 0.02) {
                const jump = last && Math.hypot(p.x - last[0], p.y - last[1]) > 1.0;
                if (jump) trail.length = 0;
                trail.push([p.x, p.y]);
                if (trail.length > 3000) trail.shift();
            }
        }
        for (const name of GRIDS) {
            const grid = state.grids[name];
            if (!grid) { delete images[name]; continue; }
            const entry = images[name] || (images[name] = { version: null, ready: null });
            if (entry.version === grid.version) continue;
            entry.version = grid.version;
            const image = new Image();
            image.onload = () => entry.ready = { image, grid };
            image.src = `/grid/${name}.png?v=${grid.version}`;
        }
    }

    function point(event) {
        const rect = canvas.getBoundingClientRect();
        return [(event.clientX - rect.left) * canvas.width / rect.width, (event.clientY - rect.top) * canvas.height / rect.height];
    }

    function toScreen(x, y) { return [canvas.width / 2 + (x - view.x) * view.scale, canvas.height / 2 - (y - view.y) * view.scale]; }
    function toWorld(sx, sy) { return [view.x + (sx - canvas.width / 2) / view.scale, view.y - (sy - canvas.height / 2) / view.scale]; }

    function line(ctx, points, color, width, dash) {
        if (points.length < 2) return;
        ctx.save();
        ctx.strokeStyle = color;
        ctx.lineWidth = width;
        ctx.setLineDash(dash || []);
        ctx.beginPath();
        points.forEach((p, i) => { const [sx, sy] = toScreen(p[0], p[1]); i ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
        ctx.stroke();
        ctx.restore();
    }

    function car(ctx, pose, color, dashed, width) {
        const f = state.footprint;
        const [sx, sy] = toScreen(pose.x, pose.y);
        const front = f.front * view.scale, rear = f.rear * view.scale, half = f.width * view.scale / 2;
        ctx.save();
        ctx.translate(sx, sy);
        ctx.rotate(-pose.yaw);
        ctx.lineWidth = width;
        ctx.strokeStyle = color;
        ctx.setLineDash(dashed ? [width * 3, width * 2] : []);
        if (!dashed) {
            ctx.fillStyle = color + "40";
            ctx.fillRect(-rear, -half, front + rear, 2 * half);
        }
        ctx.strokeRect(-rear, -half, front + rear, 2 * half);
        ctx.setLineDash([]);
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(front, 0);
        ctx.moveTo(front - half * 0.7, -half * 0.7);
        ctx.lineTo(front, 0);
        ctx.lineTo(front - half * 0.7, half * 0.7);
        ctx.stroke();
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(0, 0, width * 1.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
    }

    function gridLines(ctx, px) {
        let step = 0.5;
        while (step * view.scale < 25) step *= 2;
        const [x0, y1] = toWorld(0, 0), [x1, y0] = toWorld(canvas.width, canvas.height);
        ctx.strokeStyle = "rgba(107, 115, 131, 0.25)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (let x = Math.ceil(x0 / step) * step; x <= x1; x += step) { const [sx] = toScreen(x, 0); ctx.moveTo(sx, 0); ctx.lineTo(sx, canvas.height); }
        for (let y = Math.ceil(y0 / step) * step; y <= y1; y += step) { const [, sy] = toScreen(0, y); ctx.moveTo(0, sy); ctx.lineTo(canvas.width, sy); }
        ctx.stroke();
        ctx.strokeStyle = ctx.fillStyle = "#e6e8ec";
        ctx.lineWidth = px;
        ctx.beginPath();
        ctx.moveTo(12 * px, canvas.height - 12 * px);
        ctx.lineTo(12 * px + step * view.scale, canvas.height - 12 * px);
        ctx.stroke();
        ctx.font = `${12 * px}px system-ui`;
        ctx.textAlign = "left";
        ctx.fillText(`${step} m`, 12 * px, canvas.height - 18 * px);
    }

    function draw() {
        const ctx = resize(canvas);
        const px = window.devicePixelRatio || 1;
        ctx.clearRect(0, 0, canvas.width, canvas.height);
        if (!state) return;
        if (!fitted && state.grids.map && !state.pose) { fit(); fitted = true; }
        if (follow && state.pose) { view.x = state.pose.x; view.y = state.pose.y; }

        ctx.imageSmoothingEnabled = false;
        for (const name of GRIDS) {
            const loaded = images[name] && images[name].ready;
            if (!enabled[name] || !loaded) continue;
            const { image, grid } = loaded;
            const [sx, sy] = toScreen(grid.x, grid.y);
            ctx.save();
            ctx.translate(sx, sy);
            ctx.rotate(-grid.yaw);
            ctx.drawImage(image, 0, -grid.height * view.scale, grid.width * view.scale, grid.height * view.scale);
            ctx.restore();
        }
        if (enabled.gridlines) gridLines(ctx, px);
        if (enabled.scan) {
            ctx.fillStyle = "#4cc9f0";
            for (const [x, y] of state.scan) { const [sx, sy] = toScreen(x, y); ctx.fillRect(sx - 1.5 * px, sy - 1.5 * px, 3 * px, 3 * px); }
        }
        if (enabled.global_path) line(ctx, state.global_path, "#ffb020", 2 * px);
        if (enabled.local_path) line(ctx, state.local_path, "#ff7ad9", 2 * px, [6 * px, 4 * px]);
        if (enabled.trajectory) line(ctx, state.trajectory, "#3ddc84", 2.5 * px);
        if (enabled.trail) line(ctx, trail, "#ff5468", 1.5 * px);
        if (enabled.goal && state.goal) car(ctx, state.goal, "#ffffff", true, 1.5 * px);
        if (enabled.footprint && state.pose) car(ctx, state.pose, "#e4002b", false, 2 * px);
        if (drag && drag.tool === "goal") {
            ctx.strokeStyle = "#3ddc84";
            ctx.lineWidth = 3 * px;
            ctx.beginPath(); ctx.moveTo(drag.startX, drag.startY); ctx.lineTo(drag.sx, drag.sy); ctx.stroke();
        }
    }

    return { init, update, draw, topics, clearTrail };
})();
