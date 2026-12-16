class DroneGUI {
    constructor() {
        this.socket = null;
        this.droneData = {};
        this.isConnected = false;
        this.lastUpdate = null;

        this.initializeSocket();
        this.setupEventListeners();
        this.setupSwarmMapLimits();
        this.updateConnectionStatus();
    }

    initializeSocket() {
        this.socket = io();

        this.socket.on('connect', () => {
            console.log('Connected to server');
            this.isConnected = true;
            this.updateConnectionStatus();
        });

        this.socket.on('disconnect', () => {
            console.log('Disconnected from server');
            this.isConnected = false;
            this.updateConnectionStatus();
        });

        this.socket.on('drone_update', (data) => {
            this.droneData = data;
            this.lastUpdate = new Date();
            this.updateDroneCards();
            this.updateSwarmMap();
            this.updateLastUpdateTime();
        });

        this.socket.on('map_config', (cfg) => {
            this.mapDefaults = cfg || {};
            this.updateSwarmMap();
        });

        this.socket.on('roaming_status', (data) => {
            console.log('Roaming status update:', data);
            document.getElementById('global-start-roaming').disabled = data.active;
            document.getElementById('global-stop-roaming').disabled = !data.active;
        });

        this.socket.on('connect_error', (error) => {
            console.error('Connection error:', error);
            this.isConnected = false;
            this.updateConnectionStatus();
        });
    }

    setupEventListeners() {
        window.addEventListener('beforeunload', () => {
            if (this.socket) {
                this.socket.disconnect();
            }
        });
    }

    updateConnectionStatus() {
        const statusIndicator = document.getElementById('status-indicator');
        const statusText = document.getElementById('status-text');

        if (this.isConnected) {
            statusIndicator.classList.add('connected');
            statusText.textContent = 'Connected';
        } else {
            statusIndicator.classList.remove('connected');
            statusText.textContent = 'Disconnected';
        }
    }

    // The swarm map's limits: the page's fields (kept in this browser) over the GUI node's defaults (map_x_limits / map_y_limits),
    // an axis without a valid pair fitted to the drones.
    setupSwarmMapLimits() {
        const ids = ['map-x-min', 'map-x-max', 'map-y-min', 'map-y-max'];
        let saved = {};
        try { saved = JSON.parse(localStorage.getItem('swarmMapLimits') || '{}') || {}; } catch (e) { saved = {}; }
        ids.forEach(id => {
            const el = document.getElementById(id);
            if (!el) return;
            if (saved[id] !== undefined && saved[id] !== '') el.value = saved[id];
            el.addEventListener('input', () => { this.saveSwarmMapLimits(); this.updateSwarmMap(); });
        });
        const fit = document.getElementById('map-fit');
        if (fit) fit.addEventListener('click', () => {
            ids.forEach(id => { const el = document.getElementById(id); if (el) el.value = ''; });
            this.saveSwarmMapLimits();
            this.updateSwarmMap();
        });
    }

    saveSwarmMapLimits() {
        const v = {};
        ['map-x-min', 'map-x-max', 'map-y-min', 'map-y-max'].forEach(id => {
            const el = document.getElementById(id);
            if (el) v[id] = el.value;
        });
        try { localStorage.setItem('swarmMapLimits', JSON.stringify(v)); } catch (e) { /* no storage: this page only */ }
    }

    swarmMapLimits(axis) {
        const lo = parseFloat((document.getElementById(`map-${axis}-min`) || {}).value);
        const hi = parseFloat((document.getElementById(`map-${axis}-max`) || {}).value);
        if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) return [lo, hi];
        const d = (this.mapDefaults || {})[axis];
        if (Array.isArray(d) && d.length === 2 && d[1] > d[0]) return d;
        return null;
    }

    // The swarm map: every drone at its position (top view) and per pair how the two place each other, from their swarm_tf links
    // summaries (relloc live per direction, room = both on the mocap, none = no common frame). One scale for both axes: the
    // drawing's height follows the shown x/y ratio (within limits); when it cannot, the shorter axis shows more of the room.
    updateSwarmMap() {
        const svg = document.getElementById('swarm-map');
        if (!svg) return;
        const NS = 'http://www.w3.org/2000/svg';
        const all = Object.values(this.droneData || {});
        const drones = all.filter(d => d.position && d.position_age_s !== null && d.position_age_s !== undefined);
        const unseen = all.filter(d => !drones.includes(d)).map(d => d.name);
        const num = d => parseInt((d.name.match(/[0-9]+$/) || ['-1'])[0], 10);
        const fresh = l => l && l.age_s !== undefined && l.age_s <= 3.0;

        // the ranges asked for, or fitted to the drones (at least 6 m, a metre of margin)
        const fitRange = (vals) => {
            if (!vals.length) vals = [0];
            const a = Math.min(...vals), b = Math.max(...vals), span = Math.max(6, b - a + 2), mid = (a + b) / 2;
            return [mid - span / 2, mid + span / 2];
        };
        let [x0, x1] = this.swarmMapLimits('x') || fitRange(drones.map(d => d.position.x));
        let [y0, y1] = this.swarmMapLimits('y') || fitRange(drones.map(d => d.position.y));

        // drawn at the panel's own width in pixels, so that text and markers keep their size whatever the view
        const W = Math.max(320, Math.round(svg.clientWidth || 640)), padL = 38, padR = 14, padT = 22, padB = 34;
        const pw = W - padL - padR;
        const H = Math.round(Math.min(640, Math.max(260, padT + padB + pw * (y1 - y0) / (x1 - x0))));
        const ph = H - padT - padB;
        const scale = Math.min(pw / (x1 - x0), ph / (y1 - y0));        // px per metre, the same for x and y
        const growX = (pw / scale - (x1 - x0)) / 2, growY = (ph / scale - (y1 - y0)) / 2;
        x0 -= growX; x1 += growX; y0 -= growY; y1 += growY;              // fill the drawing at that scale
        const px = x => padL + (x - x0) * scale, py = y => padT + (y1 - y) * scale;
        svg.setAttribute('viewBox', `0 0 ${W} ${H}`);

        const el = (tag, attrs, text) => {
            const e = document.createElementNS(NS, tag);
            for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
            if (text !== undefined) e.textContent = text;
            return e;
        };
        svg.replaceChildren();
        const defs = el('defs', {});
        const clip = el('clipPath', { id: 'swarm-map-clip' });
        clip.appendChild(el('rect', { x: padL, y: padT, width: pw, height: ph }));
        defs.appendChild(clip);
        svg.appendChild(defs);
        svg.appendChild(el('rect', { x: padL, y: padT, width: pw, height: ph, class: 'map-bg' }));

        // grid: the finest of 0.5, 1, 2, 5, 10, 20, 50 m with at least 24 px between lines
        const step = [0.5, 1, 2, 5, 10, 20, 50].find(s => s * scale >= 24) || 100;
        const fmt = v => (Math.abs(v) < 1e-9 ? 0 : v).toFixed(step < 1 ? 1 : 0);
        for (let gx = Math.ceil(x0 / step) * step; gx <= x1 + 1e-9; gx += step) {
            svg.appendChild(el('line', { x1: px(gx), y1: padT, x2: px(gx), y2: padT + ph, class: Math.abs(gx) < 1e-9 ? 'map-axis' : 'map-grid' }));
            svg.appendChild(el('text', { x: px(gx), y: padT + ph + 14, class: 'map-tick', 'text-anchor': 'middle' }, fmt(gx)));
        }
        for (let gy = Math.ceil(y0 / step) * step; gy <= y1 + 1e-9; gy += step) {
            svg.appendChild(el('line', { x1: padL, y1: py(gy), x2: padL + pw, y2: py(gy), class: Math.abs(gy) < 1e-9 ? 'map-axis' : 'map-grid' }));
            svg.appendChild(el('text', { x: padL - 6, y: py(gy) + 4, class: 'map-tick', 'text-anchor': 'end' }, fmt(gy)));
        }
        svg.appendChild(el('text', { x: padL + pw, y: padT + ph + 28, class: 'map-tick', 'text-anchor': 'end' }, `x (m) · grid ${step} m`));
        svg.appendChild(el('text', { x: padL - 6, y: padT - 8, class: 'map-tick', 'text-anchor': 'end' }, 'y (m)'));

        const plot = el('g', { 'clip-path': 'url(#swarm-map-clip)' });   // the pair lines, cut at the view's edge
        svg.appendChild(plot);
        const marks = el('g', {});                                       // the drones in the view (their names may cross the edge)
        svg.appendChild(marks);
        // the pairs
        const pairMode = (a, b) => {
            const la = fresh(a.links) ? a.links : null, lb = fresh(b.links) ? b.links : null;
            const na = String(num(a)), nb = String(num(b));
            if ((la && la.room.includes(num(b))) || (lb && lb.room.includes(num(a)))) return 'room';
            const ca = la && (nb in la.relloc), cb = lb && (na in lb.relloc);
            if (ca || cb) {
                const n = (ca && la.relloc[nb] === 1 ? 1 : 0) + (cb && lb.relloc[na] === 1 ? 1 : 0);
                return n === 2 ? 'relloc' : (n === 1 ? 'relloc-one' : 'relloc-wait');
            }
            if ((la && la.none.includes(num(b))) || (lb && lb.none.includes(num(a)))) return 'none';
            return null;  // no summary yet
        };
        for (let i = 0; i < drones.length; i++) {
            for (let j = i + 1; j < drones.length; j++) {
                const a = drones[i], b = drones[j], mode = pairMode(a, b);
                if (!mode) continue;
                plot.appendChild(el('line', { x1: px(a.position.x), y1: py(a.position.y), x2: px(b.position.x), y2: py(b.position.y),
                                              class: `edge edge-${mode}` }));
            }
        }
        // the drones (those outside the view are named below the map)
        const outside = [];
        drones.forEach(d => {
            const x = px(d.position.x), y = py(d.position.y);
            if (d.position.x < x0 || d.position.x > x1 || d.position.y < y0 || d.position.y > y1) {
                outside.push(`${d.name} (${d.position.x.toFixed(1)}, ${d.position.y.toFixed(1)})`);
                return;
            }
            const g = el('g', { class: `map-drone ${d.connected && d.position_age_s <= 2.0 ? 'is-connected' : 'is-lost'}` });
            g.appendChild(el('circle', { cx: x, cy: y, r: 13 }));
            g.appendChild(el('text', { x: x, y: y + 4, 'text-anchor': 'middle', class: 'map-num' }, `${num(d)}`));
            g.appendChild(el('text', { x: x, y: y + 27, 'text-anchor': 'middle', class: 'map-label' },
                             `${d.name} · ${d.position.z.toFixed(1)} m`));
            marks.appendChild(g);
        });
        const notes = [];
        if (unseen.length) notes.push(`no position yet: ${unseen.join(', ')}`);
        if (outside.length) notes.push(`outside the view: ${outside.join(', ')}`);
        if (notes.length) svg.appendChild(el('text', { x: padL, y: H - 6, class: 'map-tick' }, notes.join(' · ')));
    }

    updateDroneCards() {
        const container = document.getElementById('drone-cards');

        if (Object.keys(this.droneData).length === 0) {
            container.innerHTML = '<div class="loading">No drone data available</div>';
            return;
        }

        const updatedCardIds = new Set();

        Object.values(this.droneData).forEach(drone => {
            const cardId = `drone-card-${drone.name}`;
            updatedCardIds.add(cardId);

            let existingCard = document.getElementById(cardId);

            if (!existingCard) {
                existingCard = this.createDroneCard(drone);
                container.appendChild(existingCard);
            } else {
                this.updateCardData(existingCard, drone);
            }
        });

        if (container.children.length > Object.keys(this.droneData).length) {
            for (const card of container.children) {
                if (card.id && !updatedCardIds.has(card.id)) {
                    card.remove();
                }
            }
        }
    }

    createDroneCard(drone) {
        const card = document.createElement('div');
        card.className = 'drone-card';
        card.id = `drone-card-${drone.name}`;

        card.innerHTML = `
            <div class="drone-header">
                <div class="drone-name">${drone.name.toUpperCase()} (Agent ${drone.agent_id})</div>
                <div class="drone-status">
                    <span class="status-badge conn-badge"></span>
                    <span class="status-badge armed-badge"></span>
                </div>
            </div>

            <div class="drone-info">
                <div class="info-row battery-info">
                    <span class="info-label">Battery:</span>
                    <div class="battery-display">
                        <div class="battery-bar-container">
                            <div class="battery-bar-level"></div>
                        </div>
                        <span class="info-value battery-text"></span>
                    </div>
                </div>
                <div class="info-row latency-info">
                    <span class="info-label">Latency:</span>
                    <span class="info-value latency-text"></span>
                </div>
                <div class="info-row">
                    <span class="info-label">Flight Mode:</span>
                    <span class="info-value flight-mode-value"></span>
                </div>
                <div class="info-row">
                    <span class="info-label">Drone State:</span>
                    <span class="info-value drone-state-value"></span>
                </div>
                <div class="info-row">
                    <span class="info-label">Status:</span>
                    <span class="info-value overall-status-value"></span>
                </div>

                <div class="info-row">
                    <span class="info-label">Nodes:</span>
                    <div class="node-health-container"></div>
                </div>

                <div class="stats-grid">
                    <span class="info-label">EKF</span>
                    <span></span> <span class="info-value stats-var"></span> <span class="info-value ekf-x"></span>
                    <span class="info-value ekf-y"></span>
                    <span class="info-value ekf-z"></span>

                    <span class="info-label">Motion Capture</span>
                    <span></span> <span></span> <span class="info-value gt-x"></span>
                    <span class="info-value gt-y"></span>
                    <span class="info-value gt-z"></span>
                </div>
            </div>

            <div class="drone-controls-container">
                <div class="drone-controls">
                    <button class="btn btn-success btn-small btn-arm" onclick="gui.sendIndividualCommand('${drone.name}', 'arm')">
                        Arm
                    </button>
                    <button class="btn btn-danger btn-small btn-disarm" onclick="gui.sendIndividualCommand('${drone.name}', 'disarm')">
                        Disarm
                    </button>
                    <button class="btn btn-primary btn-small btn-takeoff" onclick="gui.sendIndividualCommand('${drone.name}', 'takeoff')">
                        Takeoff
                    </button>
                    <button class="btn btn-warning btn-small btn-land" onclick="gui.sendIndividualCommand('${drone.name}', 'land')">
                        Land
                    </button>
                </div>
                <div class="drone-controls planning-controls">
                    <button class="btn btn-info btn-small btn-plan-start" onclick="gui.sendIndividualCommand('${drone.name}', 'planning_start')">
                        Start Planning
                    </button>
                    <button class="btn btn-danger btn-small btn-plan-stop" onclick="gui.sendIndividualCommand('${drone.name}', 'planning_stop')">
                        Stop Planning
                    </button>
                </div>
                <div class="drone-controls goal-controls">
                    <input type="number" class="goal-input" id="goal-x-${drone.name}" placeholder="X">
                    <input type="number" class="goal-input" id="goal-y-${drone.name}" placeholder="Y">
                    <input type="number" class="goal-input" id="goal-z-${drone.name}" placeholder="Z">
                    <button class="btn btn-success btn-small goal-button btn-send-goal" onclick="gui.sendGoalCommand('${drone.name}')">
                        Send Goal
                    </button>
                </div>
                <div class="drone-controls kill-controls">
                    <button class="btn btn-danger btn-small btn-kill" onclick="gui.sendIndividualCommand('${drone.name}', 'kill')">
                        KILL
                    </button>
                </div>
            </div>
        `;

        this.updateCardData(card, drone);
        return card;
    }

    updateCardData(card, drone) {
        card.classList.toggle('connected', drone.connected);
        card.classList.toggle('armed', drone.armed);

        // --- Battery Logic ---
        const battery = drone.battery_percent;
        let batteryClass = 'unknown';
        const isLow = (battery <= 20 && battery >= 0) || (drone.voltage_v > 0 && drone.voltage_v <= 21.0);

        if (battery < 0) {
            batteryClass = 'unknown';
        } else if (isLow) {
            batteryClass = 'low';
        } else if (battery <= 50) {
            batteryClass = 'medium';
        }

        const batteryText = battery < 0 ? 'N/A' : `${battery}% (${drone.voltage_v.toFixed(2)} V)`;

        card.querySelector('.battery-info').className = `info-row battery-info ${batteryClass}`;
        card.querySelector('.battery-bar-level').style.width = `${battery < 0 ? 0 : battery}%`;
        card.querySelector('.battery-text').textContent = batteryText;
        card.classList.toggle('low-battery', batteryClass === 'low');

        // --- Latency Logic ---
        const latency = drone.latency_ms;
        let latencyClass = (latency < 0) ? 'unknown' : (latency > 10.0 ? 'high' : 'normal');
        const latencyText = latency < 0 ? 'N/A' : `${latency.toFixed(1)} ms`;

        card.querySelector('.latency-info').className = `info-row latency-info ${latencyClass}`;
        card.querySelector('.latency-text').textContent = latencyText;

        // --- Update Status Badges ---
        const connBadge = card.querySelector('.conn-badge');
        connBadge.textContent = drone.connected ? 'ONLINE' : 'OFFLINE';
        connBadge.classList.toggle('status-connected', drone.connected);
        connBadge.classList.toggle('status-disconnected', !drone.connected);

        const armedBadge = card.querySelector('.armed-badge');
        armedBadge.textContent = drone.armed ? 'ARMED' : 'DISARMED';
        armedBadge.classList.toggle('status-armed', drone.armed);
        armedBadge.classList.toggle('status-disarmed', !drone.armed);

        // --- Update Node Health Dots (NEW) ---
        const healthContainer = card.querySelector('.node-health-container');
        healthContainer.innerHTML = ''; // Clear current dots
        if (drone.node_health) {
            // Mapping and Planner are requested specifically
            ["Mapping", "Planner"].forEach(nodeName => {
                const isOnline = drone.node_health[nodeName] || false;
                const dot = document.createElement('span');
                dot.className = `node-dot ${isOnline ? 'online' : 'offline'}`;
                dot.title = nodeName; // Tooltip for hover
                healthContainer.appendChild(dot);
            });
        }

        // --- Update Info Text ---
        card.querySelector('.flight-mode-value').textContent = this.formatModeName(drone.mode);
        card.querySelector('.drone-state-value').textContent = this.formatStateName(drone.state);
        card.querySelector('.overall-status-value').textContent = this.getOverallStatus(drone);

        // --- Update Stats (EKF & Motion Capture) ---
        const pos = drone.position || {x:0, y:0, z:0};
        const gt = drone.ground_truth || {x:0, y:0, z:0};
        const varStats = drone.ekf_variance || {h:0, v:0};

        // Format: If non-negative, add a leading space. This matches the width of '-' for negatives.
        const fmtNum = (n) => (n >= 0 ? ' ' : '') + n.toFixed(1);
        const fmtVar = (n) => n.toFixed(1);

        // Variance (Horizontal Only)
        const varElem = card.querySelector('.stats-var');
        varElem.textContent = `V:${fmtVar(varStats.h)}`;

        // Color Logic for Variance
        const hVar = varStats.h;
        varElem.style.color = ''; // Reset
        varElem.style.fontWeight = '600';
        if (hVar > 1.0) {
            varElem.style.color = '#f43f5e'; // Red
        } else if (hVar >= 0.1) {
            varElem.style.color = '#facc15'; // Yellow
        }

        // Positions: Include a space after the colon for spacing
        card.querySelector('.ekf-x').textContent = `X:${fmtNum(pos.x)}`;
        card.querySelector('.ekf-y').textContent = `Y:${fmtNum(pos.y)}`;
        card.querySelector('.ekf-z').textContent = `Z:${fmtNum(pos.z)}`;

        card.querySelector('.gt-x').textContent = `X:${fmtNum(gt.x)}`;
        card.querySelector('.gt-y').textContent = `Y:${fmtNum(gt.y)}`;
        card.querySelector('.gt-z').textContent = `Z:${fmtNum(gt.z)}`;


        // --- Update Button Disabled States ---
        card.querySelector('.btn-arm').disabled = !drone.connected || drone.armed;
        card.querySelector('.btn-disarm').disabled = !drone.connected || !drone.armed;
        card.querySelector('.btn-takeoff').disabled = !drone.connected || !drone.armed || drone.state === 'TAKING_OFF';
        card.querySelector('.btn-land').disabled = !drone.connected || drone.state === 'IDLE' || drone.state === 'LANDING';
        card.querySelector('.btn-plan-start').disabled = !drone.connected;
        card.querySelector('.btn-plan-stop').disabled = !drone.connected;
        card.querySelector('.btn-send-goal').disabled = !drone.connected;
        card.querySelector('.btn-kill').disabled = !drone.connected;
    }

    formatStateName(state) {
        const stateNames = {
            'IDLE': 'Idle', 'TAKING_OFF': 'Taking Off', 'HOVERING': 'Hovering',
            'OFFBOARD': 'Offboard', 'LANDING': 'Landing', 'UNKNOWN': 'Unknown'
        };
        return stateNames[state] || state;
    }

    formatModeName(mode) {
        const modeNames = {
            'MANUAL': 'Manual', 'POSCTL': 'Position', 'AUTO.LOITER': 'Loiter',
            'AUTO.TAKEOFF': 'Auto Takeoff', 'AUTO.LAND': 'Auto Land',
            'OFFBOARD': 'Offboard', 'UNKNOWN': 'Unknown'
        };
        return modeNames[mode] || mode;
    }

    getOverallStatus(drone) {
        if (!drone.connected) { return 'Disconnected'; }

        const isLow = (drone.battery_percent <= 20 && drone.battery_percent >= 0) || (drone.voltage_v > 0 && drone.voltage_v <= 21.0);
        if (isLow) { return 'Low Battery'; }

        if (drone.latency_ms > 10.0) { return 'High Latency'; }
        if (drone.state === 'TAKING_OFF') { return 'Taking Off...'; }
        if (drone.state === 'LANDING') { return 'Landing...'; }
        if (drone.state === 'HOVERING') { return 'Hovering'; }
        if (drone.state === 'OFFBOARD') { return 'In Mission'; }
        if (drone.armed) { return 'Armed & Ready'; }
        return 'Standby';
    }

    updateLastUpdateTime() {
        const element = document.getElementById('last-update');
        if (this.lastUpdate) {
            element.textContent = this.lastUpdate.toLocaleTimeString();
        }
    }

    sendGlobalCommand(command) {
        if (!this.isConnected) {
            this.showError('Not connected to server');
            return;
        }
        console.log(`Sending global command: ${command}`);
        this.socket.emit('global_command', { command: command });
        this.showNotification(`Global ${command} command sent`);

        let buttonId = `global-${command}`;
        if (command === 'planning_start' || command === 'planning_stop') {
            buttonId = `global-${command.replace('_', '-')}`;
        }
        const button = document.getElementById(buttonId);
        if (button && command !== 'kill' && command !== 'land') {
            button.disabled = true;
            setTimeout(() => { button.disabled = false; }, 2000);
        }
    }

    sendIndividualCommand(drone, command) {
        if (!this.isConnected) {
            this.showError('Not connected to server');
            return;
        }
        console.log(`Sending command to ${drone}: ${command}`);
        this.socket.emit('individual_command', {
            drone: drone, command: command
        });
        this.showNotification(`${command} command sent to ${drone.toUpperCase()}`);
    }

    sendGoalCommand(drone) {
        if (!this.isConnected) {
            this.showError('Not connected to server');
            return;
        }
        const x = document.getElementById(`goal-x-${drone}`).value;
        const y = document.getElementById(`goal-y-${drone}`).value;
        const z = document.getElementById(`goal-z-${drone}`).value;
        if (x === '' || y === '' || z === '') {
            this.showError('All X, Y, and Z coordinates are required');
            return;
        }
        const goal = {
            drone: drone, x: parseFloat(x), y: parseFloat(y), z: parseFloat(z)
        };
        console.log(`Sending goal to ${drone}:`, goal);
        this.socket.emit('individual_goal', goal);
        this.showNotification(`Goal sent to ${drone.toUpperCase()}`);
    }

    sendRoamingCommand(command) {
        if (!this.isConnected) {
            this.showError('Not connected to server');
            return;
        }

        if (command === 'start') {
            const radius = document.getElementById('roam-radius').value;
            const center_height = document.getElementById('roam-center-height').value;
            const cylinder_height = document.getElementById('roam-cyl-height').value;

            if (radius === '' || center_height === '' || cylinder_height === '') {
                this.showError('All roaming parameters are required');
                return;
            }

            const data = {
                radius: parseFloat(radius),
                center_height: parseFloat(center_height),
                cylinder_height: parseFloat(cylinder_height)
            };

            this.socket.emit('start_roaming', data);
            this.showNotification('Start Roaming command sent');

        } else if (command === 'stop') {
            this.socket.emit('stop_roaming', {});
            this.showNotification('Stop Roaming command sent');
        }
    }

    showNotification(message) {
        const notification = document.createElement('div');
        notification.style.cssText = `
            position: fixed; top: 20px; right: 20px; background: #4CAF50; color: white;
            padding: 15px 20px; border-radius: 8px; box-shadow: 0 4px 12px rgba(0,0,0,0.2);
            z-index: 1000; font-weight: 600;`;
        notification.textContent = message;
        document.body.appendChild(notification);
        setTimeout(() => { notification.remove(); }, 3000);
    }

    showError(message) {
        const notification = document.createElement('div');
        notification.style.cssText = `
            position: fixed; top: 20px; right: 20px; background: #f44336; color: white;
            padding: 15px 20px; border-radius: 8px; box-shadow: 0 4px 12px rgba(0,0,0,0.2);
            z-index: 1000; font-weight: 600;`;
        notification.textContent = `Error: ${message}`;
        document.body.appendChild(notification);
        setTimeout(() => { notification.remove(); }, 5000);
    }
}

// Global functions
function sendGlobalCommand(command) { gui.sendGlobalCommand(command); }
function sendIndividualCommand(drone, command) { gui.sendIndividualCommand(drone, command); }
function sendGoalCommand(drone) { gui.sendGoalCommand(drone); }
function sendRoamingCommand(command) { gui.sendRoamingCommand(command); }

// Initialize
let gui;
document.addEventListener('DOMContentLoaded', () => {
    gui = new DroneGUI();
});
