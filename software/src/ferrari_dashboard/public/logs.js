const Logs = (() => {
    const LEVELS = [
        { value: 10, label: "DEBUG", css: "debug", color: "#8b93a1" },
        { value: 20, label: "INFO", css: "info", color: "#4cc9f0" },
        { value: 30, label: "WARN", css: "warn", color: "#ffb020" },
        { value: 40, label: "ERROR", css: "error", color: "#ff6b81" },
        { value: 50, label: "FATAL", css: "error", color: "#ff6b81" },
    ];
    const BUFFER = 3000, ROWS = 1000;
    const entries = [];
    const nodes = multiSelect("node-menu", "nodes", "hidden-nodes");
    const packages = multiSelect("package-menu", "packages", "hidden-packages");
    const hiddenLevels = new Set(loadStored("hidden-levels", []));
    let seq = 0, session = null, paused = false, dirty = true, pending = [];
    let $rows, $scroll, $search;

    function levelOf(value) {
        return LEVELS.reduce((found, level) => value >= level.value ? level : found, LEVELS[0]);
    }

    function packageOf(node) {
        if (node === "ferrari_node") return "vehicle";
        return node.includes(".") ? node.split(".")[0] : "other";
    }

    function multiSelect(id, noun, key) {
        const names = new Set();
        const hidden = new Set(loadStored(key, []));
        let summary, list;

        function changed() {
            store(key, [...hidden]);
            render();
            dirty = true;
        }

        function render() {
            list.replaceChildren(...[...names].sort().map((name) => {
                const label = document.createElement("label");
                const box = document.createElement("input");
                box.type = "checkbox";
                box.checked = !hidden.has(name);
                box.addEventListener("change", () => {
                    if (box.checked) hidden.delete(name); else hidden.add(name);
                    changed();
                });
                label.append(box, name);
                return label;
            }));
            const shown = [...names].filter((n) => !hidden.has(n)).length;
            summary.textContent = shown === names.size ? `All ${noun}` : `${shown}/${names.size} ${noun}`;
        }

        function init() {
            const menu = document.getElementById(id);
            summary = document.createElement("summary");
            list = document.createElement("div");
            const body = document.createElement("div");
            const row = document.createElement("div");
            body.className = "menu-body";
            row.className = "row";
            for (const [text, action] of [["All", () => hidden.clear()], ["None", () => names.forEach((n) => hidden.add(n))]]) {
                const button = document.createElement("button");
                button.textContent = text;
                button.addEventListener("click", () => { action(); changed(); });
                row.append(button);
            }
            body.append(row, list);
            menu.append(summary, body);
            document.addEventListener("click", (event) => { if (event.target.isConnected && !menu.contains(event.target)) menu.open = false; });
            render();
        }

        return {
            init,
            has: (name) => !hidden.has(name),
            add: (name) => { if (!names.has(name)) { names.add(name); render(); } },
            only: (name) => { names.forEach((n) => hidden.add(n)); hidden.delete(name); changed(); },
        };
    }

    function init() {
        $rows = document.getElementById("log-rows");
        $scroll = document.getElementById("log-scroll");
        $search = document.getElementById("log-search");
        const box = document.getElementById("log-levels");
        for (const level of LEVELS) {
            const button = document.createElement("button");
            button.className = "level" + (hiddenLevels.has(level.value) ? "" : " active");
            button.style.setProperty("--level", level.color);
            button.textContent = level.label;
            button.addEventListener("click", () => {
                if (!hiddenLevels.delete(level.value)) hiddenLevels.add(level.value);
                button.classList.toggle("active", !hiddenLevels.has(level.value));
                store("hidden-levels", [...hiddenLevels]);
                dirty = true;
            });
            box.append(button);
        }
        $search.addEventListener("input", () => dirty = true);
        const pause = document.getElementById("btn-log-pause");
        pause.addEventListener("click", () => {
            paused = !paused;
            pause.classList.toggle("active", paused);
            pause.textContent = paused ? "Resume" : "Pause";
            if (!paused) dirty = true;
        });
        document.getElementById("btn-log-clear").addEventListener("click", () => { entries.length = 0; pending = []; dirty = true; });
        nodes.init();
        packages.init();
    }

    function matches(entry) {
        if (hiddenLevels.has(levelOf(entry.level).value) || !nodes.has(entry.node) || !packages.has(packageOf(entry.node))) return false;
        const query = $search.value.trim().toLowerCase();
        if (!query) return true;
        const text = (entry.node + " " + entry.text).toLowerCase();
        if (query.startsWith("-") && query.length > 1) return !text.includes(query.slice(1));
        return text.includes(query);
    }

    function row(entry) {
        const level = levelOf(entry.level);
        const element = document.createElement("div");
        element.className = "log-row " + level.css;
        const time = new Date(entry.t * 1000);
        const cells = [time.toLocaleTimeString("en-GB") + "." + String(time.getMilliseconds()).padStart(3, "0").slice(0, 2), level.label, entry.node, entry.text].map((text) => {
            const span = document.createElement("span");
            span.textContent = text;
            return span;
        });
        let hash = 0;
        for (const c of entry.node) hash = (hash * 31 + c.charCodeAt(0)) % 360;
        cells[2].style.color = `hsl(${hash}, 65%, 70%)`;
        cells[2].title = `Show only ${entry.node}`;
        cells[2].addEventListener("click", () => nodes.only(entry.node));
        element.append(...cells);
        return element;
    }

    async function fetchNew() {
        const response = await fetch("/api/logs?since=" + seq, { cache: "no-store" });
        const data = await response.json();
        if (session !== data.session) {
            const restarted = session !== null;
            session = data.session;
            if (restarted) { seq = 0; return; }
        }
        seq = data.seq;
        for (const entry of data.entries) {
            entries.push(entry);
            pending.push(entry);
            nodes.add(entry.node);
            packages.add(packageOf(entry.node));
        }
        if (entries.length > BUFFER) entries.splice(0, entries.length - BUFFER);
        if (pending.length > ROWS) pending.splice(0, pending.length - ROWS);
    }

    function draw() {
        if (paused && !dirty) return;
        const atBottom = $scroll.scrollHeight - $scroll.scrollTop - $scroll.clientHeight < 30;
        if (dirty) {
            $rows.replaceChildren(...entries.filter(matches).sort((a, b) => a.t - b.t).slice(-ROWS).map(row));
        } else if (pending.length) {
            $rows.append(...pending.filter(matches).map(row));
            while ($rows.childElementCount > ROWS) $rows.firstElementChild.remove();
        } else {
            return;
        }
        pending = [];
        if (atBottom || dirty) $scroll.scrollTop = $scroll.scrollHeight;
        dirty = false;
        const warnings = entries.filter((e) => e.level >= 30 && e.level < 40).length;
        const errors = entries.filter((e) => e.level >= 40).length;
        document.getElementById("log-count").textContent = `${$rows.childElementCount} shown · ${warnings} warnings · ${errors} errors`;
    }

    return { init, fetchNew, draw };
})();
