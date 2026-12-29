const Charts = (() => {
    const degrees = (v) => v === null || v === undefined ? null : v * 180 / Math.PI;
    const CHARTS = [
        { title: "Speed", unit: "m/s", min: 0.5, series: [
            { label: "actual", color: "#e4002b", get: (s) => s.speed },
            { label: "target", color: "#3ddc84", get: (s) => s.target_speed },
            { label: "command", color: "#ffb020", get: (s) => s.cmd_speed }] },
        { title: "Steering command", unit: "°", min: 5, series: [
            { label: "command", color: "#ffb020", get: (s) => degrees(s.cmd_steer) }] },
        { title: "Lateral error", unit: "m", min: 0.05, series: [
            { label: "error", color: "#4cc9f0", get: (s) => s.lateral_error }] },
        { title: "Heading error", unit: "°", min: 5, series: [
            { label: "error", color: "#ff7ad9", get: (s) => degrees(s.heading_error) }] },
        { title: "Yaw rate", unit: "rad/s", min: 0.5, series: [
            { label: "actual", color: "#e4002b", get: (s) => s.yaw_rate }] },
        { title: "Longitudinal error", unit: "m", min: 0.05, series: [
            { label: "error", color: "#4cc9f0", get: (s) => s.longitudinal_error }] },
    ];
    const history = [];
    let paused = false, frozen = [];

    function init(container) {
        for (const chart of CHARTS) {
            const box = document.createElement("div");
            box.className = "chart";
            const title = document.createElement("h3");
            title.append(chart.title);
            for (const series of chart.series) {
                series.value = document.createElement("span");
                series.value.style.color = series.color;
                title.append(series.value);
            }
            chart.canvas = document.createElement("canvas");
            box.append(title, chart.canvas);
            container.append(box);
        }
        const button = document.getElementById("btn-chart-pause");
        button.addEventListener("click", () => {
            paused = !paused;
            frozen = history.slice();
            button.classList.toggle("active", paused);
        });
    }

    function push(state) {
        history.push({ t: state.time, values: CHARTS.flatMap((c) => c.series.map((s) => s.get(state))) });
        while (history.length && state.time - history[0].t > 60) history.shift();
    }

    function draw() {
        const data = paused ? frozen : history;
        const span = Number(document.getElementById("chart-window").value);
        const now = data.length ? data[data.length - 1].t : 0;
        const visible = data.filter((d) => now - d.t <= span);
        const px = window.devicePixelRatio || 1;
        let index = 0;
        for (const chart of CHARTS) {
            const ctx = resize(chart.canvas);
            const w = chart.canvas.width, h = chart.canvas.height;
            const columns = chart.series.map(() => index++);
            let peak = chart.min;
            for (const d of visible) for (const i of columns) if (d.values[i] !== null) peak = Math.max(peak, Math.abs(d.values[i]));
            peak *= 1.1;
            const y = (v) => h / 2 - (v / peak) * (h / 2 - 4 * px);
            ctx.clearRect(0, 0, w, h);
            ctx.fillStyle = "#0b0d11";
            ctx.fillRect(0, 0, w, h);
            ctx.strokeStyle = "#272c36";
            ctx.lineWidth = px;
            ctx.beginPath();
            for (const v of [-peak / 2, 0, peak / 2]) { ctx.moveTo(0, y(v)); ctx.lineTo(w, y(v)); }
            ctx.stroke();
            ctx.fillStyle = "#8b93a1";
            ctx.font = `${10 * px}px system-ui`;
            ctx.textAlign = "left";
            for (const v of [peak / 2, 0, -peak / 2]) ctx.fillText(v.toFixed(peak < 1 ? 2 : 1), 4 * px, y(v) - 3 * px);
            chart.series.forEach((series, k) => {
                const column = columns[k];
                ctx.strokeStyle = series.color;
                ctx.lineWidth = 2 * px;
                ctx.beginPath();
                let started = false, last = 0;
                for (const d of visible) {
                    const v = d.values[column];
                    if (v === null || v === undefined) { started = false; continue; }
                    const x = w - ((now - d.t) / span) * w;
                    if (!started || d.t - last > 0.5) ctx.moveTo(x, y(v)); else ctx.lineTo(x, y(v));
                    started = true;
                    last = d.t;
                }
                ctx.stroke();
                const current = visible.length ? visible[visible.length - 1].values[column] : null;
                series.value.textContent = `${series.label} ${current === null || current === undefined ? "-" : current.toFixed(2)} ${chart.unit}`;
            });
        }
    }

    return { init, push, draw };
})();
