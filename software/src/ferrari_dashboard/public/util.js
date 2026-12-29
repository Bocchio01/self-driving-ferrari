function loadStored(key, fallback) {
    try {
        const value = JSON.parse(localStorage.getItem("ferrari." + key));
        return value === null ? fallback : value;
    } catch (e) {
        return fallback;
    }
}

function store(key, value) {
    localStorage.setItem("ferrari." + key, JSON.stringify(value));
}

function resize(canvas) {
    const ratio = window.devicePixelRatio || 1;
    const w = Math.round(canvas.clientWidth * ratio);
    const h = Math.round(canvas.clientHeight * ratio);
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    return canvas.getContext("2d");
}
