// =============================================================================
// FORKLIFT ROBOT - UNIFIED DASHBOARD CONTROLLER
// NVIDIA Jetson Dashboard + ESP32 Motor RC + LiDAR SLAM + Nav2 Target Dispatch
// =============================================================================

(() => {
    // ---------------------------------------------------------------------------
    // 1. ROS 2 WebSocket Connection via rosbridge (with Auto-Reconnect)
    // ---------------------------------------------------------------------------
    const ros = new ROSLIB.Ros();
    let isConnecting = false;

    const rosDot = document.getElementById("rosDot");
    const connectionStatus = document.getElementById("connectionStatus");
    const espDot = document.getElementById("espDot");
    const espStatus = document.getElementById("espStatus");
    const motorLinkTag = document.getElementById("motorLinkTag");
    const cameraFeed = document.getElementById("cameraFeed");
    const cameraPlaceholder = document.getElementById("cameraPlaceholder");
    const mapStatus = document.getElementById("mapStatus");
    const navGoalStatus = document.getElementById("navGoalStatus");

    function updateDot(dotEl, labelEl, text, state) {
        if (!dotEl) return;
        dotEl.style.background = state === "ok" ? "#34d399" : state === "warn" ? "#f59e0b" : "#fb7185";
        dotEl.style.boxShadow = `0 0 10px ${dotEl.style.background}`;
        if (labelEl) labelEl.textContent = text;
    }

    function connectRos() {
        if (isConnecting || ros.isConnected) return;
        isConnecting = true;
        try {
            ros.connect(`ws://${window.location.hostname}:9090`);
        } catch (e) {
            isConnecting = false;
        }
    }

    ros.on("connection", () => {
        isConnecting = false;
        updateDot(rosDot, connectionStatus, "ROS 2: Online", "ok");
    });

    ros.on("error", (error) => {
        isConnecting = false;
        updateDot(rosDot, connectionStatus, "ROS 2: Error", "err");
    });

    ros.on("close", () => {
        isConnecting = false;
        updateDot(rosDot, connectionStatus, "ROS 2: Disconnected", "err");
        setTimeout(connectRos, 2500);
    });

    // Start connection and maintain reconnect interval
    connectRos();
    setInterval(() => {
        if (!ros.isConnected) connectRos();
    }, 4000);

    // ---------------------------------------------------------------------------
    // 2. Manual RC Motor & Forklift Controls (Communicating with ESP32 via Jetson)
    // ---------------------------------------------------------------------------
    const speedEl      = document.getElementById("speed");
    const speedValue   = document.getElementById("speedValue");
    const forkSpeedEl  = document.getElementById("forkSpeed");
    const forkSpeedVal = document.getElementById("forkSpeedValue");
    let speed     = Number(speedEl     ? speedEl.value     : 70);
    let forkSpeed = Number(forkSpeedEl ? forkSpeedEl.value : 140);
    let driveAction = null;
    let liftAction = null;
    let lastMotorSend = 0;

    if (speedEl && speedValue) {
        speedEl.addEventListener("input", () => {
            speed = Number(speedEl.value);
            speedValue.textContent = speed;
            if (driveAction) sendMotor(driveAction);
        });
    }

    if (forkSpeedEl && forkSpeedVal) {
        forkSpeedEl.addEventListener("input", () => {
            forkSpeed = Number(forkSpeedEl.value);
            forkSpeedVal.textContent = forkSpeed;
            if (liftAction) sendMotor(liftAction);
        });
    }

    const LIFT_ACTIONS = new Set(["UP", "DOWN"]);

    function sendMotor(action) {
        lastMotorSend = Date.now();
        const s = LIFT_ACTIONS.has(action) ? forkSpeed : speed;
        const url = `/api/motor?a=${encodeURIComponent(action)}&s=${s}`;
        fetch(url, { cache: "no-store" })
            .then(res => res.json())
            .then(data => {
                if (data.success) {
                    if (motorLinkTag) {
                        motorLinkTag.textContent = `LINK: ${action}`;
                        motorLinkTag.style.color = "#34d399";
                    }
                } else {
                    if (motorLinkTag) {
                        motorLinkTag.textContent = "LINK: ERROR";
                        motorLinkTag.style.color = "#fb7185";
                    }
                }
            })
            .catch(() => {
                if (motorLinkTag) {
                    motorLinkTag.textContent = "LINK: NO RESP";
                    motorLinkTag.style.color = "#fb7185";
                }
            });
    }

    function buttonFor(action) {
        return document.querySelector(`[data-drive="${action}"], [data-lift="${action}"]`);
    }

    function markButton(action, active) {
        const btn = buttonFor(action);
        if (btn) btn.classList.toggle("active", active);
    }

    function startDrive(action) {
        if (liftAction) {
            markButton(liftAction, false);
            liftAction = null;
            sendMotor("LS");
        }
        if (driveAction && driveAction !== action) markButton(driveAction, false);
        driveAction = action;
        markButton(action, true);
        sendMotor(action);
    }

    function endDrive(action) {
        if (driveAction !== action) return;
        driveAction = null;
        markButton(action, false);
        sendMotor("S");
    }

    function startLift(action) {
        if (driveAction) {
            markButton(driveAction, false);
            driveAction = null;
            sendMotor("S");
        }
        if (liftAction && liftAction !== action) markButton(liftAction, false);
        liftAction = action;
        markButton(action, true);
        sendMotor(action);
    }

    function endLift(action) {
        if (liftAction !== action) return;
        liftAction = null;
        markButton(action, false);
        sendMotor("LS");
    }

    function emergencyStop() {
        if (driveAction) markButton(driveAction, false);
        if (liftAction) markButton(liftAction, false);
        driveAction = null;
        liftAction = null;

        fetch("/api/estop", { method: "POST" })
            .then(res => res.json())
            .then(() => {
                if (motorLinkTag) {
                    motorLinkTag.textContent = "EMERGENCY STOPPED";
                    motorLinkTag.style.color = "#fb7185";
                }
            });
    }

    // Bind pointer events for drive pad
    document.querySelectorAll("[data-drive]").forEach(button => {
        const action = button.dataset.drive;
        button.addEventListener("pointerdown", event => {
            event.preventDefault();
            button.setPointerCapture(event.pointerId);
            startDrive(action);
        });
        ["pointerup", "pointercancel", "lostpointercapture"].forEach(name =>
            button.addEventListener(name, () => endDrive(action))
        );
        button.addEventListener("contextmenu", event => event.preventDefault());
    });

    // Bind pointer events for lift pad
    document.querySelectorAll("[data-lift]").forEach(button => {
        const action = button.dataset.lift;
        button.addEventListener("pointerdown", event => {
            event.preventDefault();
            button.setPointerCapture(event.pointerId);
            startLift(action);
        });
        ["pointerup", "pointercancel", "lostpointercapture"].forEach(name =>
            button.addEventListener(name, () => endLift(action))
        );
        button.addEventListener("contextmenu", event => event.preventDefault());
    });

    document.getElementById("rcStop")?.addEventListener("pointerdown", event => {
        event.preventDefault();
        if (driveAction) markButton(driveAction, false);
        driveAction = null;
        sendMotor("S");
    });

    document.getElementById("emergency")?.addEventListener("pointerdown", event => {
        event.preventDefault();
        emergencyStop();
    });

    document.getElementById("quickEstop")?.addEventListener("click", () => {
        emergencyStop();
    });

    // Keyboard shortcuts
    const keyMap = {
        w: "F", s: "B", a: "L", d: "R", r: "UP", f: "DOWN"
    };

    window.addEventListener("keydown", event => {
        if (event.code === "Space") {
            event.preventDefault();
            emergencyStop();
            return;
        }
        const key = event.key.toLowerCase();
        const action = keyMap[key];
        if (!action || event.repeat) return;
        event.preventDefault();
        if (action === "UP" || action === "DOWN") startLift(action);
        else startDrive(action);
    });

    window.addEventListener("keyup", event => {
        const key = event.key.toLowerCase();
        const action = keyMap[key];
        if (!action) return;
        if (action === "UP" || action === "DOWN") endLift(action);
        else endDrive(action);
    });

    // Refresh ESP32 watchdog (500ms timeout) while holding a button
    setInterval(() => {
        if (driveAction) sendMotor(driveAction);
        else if (liftAction) sendMotor(liftAction);
    }, 180);

    // Stop on blur
    window.addEventListener("blur", emergencyStop);
    window.addEventListener("pagehide", emergencyStop);
    document.addEventListener("visibilitychange", () => {
        if (document.hidden) emergencyStop();
    });

    // ---------------------------------------------------------------------------
    // 3. Live LiDAR Scan & SLAM Occupancy Map Rendering + Tap-to-Navigate
    // ---------------------------------------------------------------------------
    const scanContainer = document.getElementById("mapView");
    let latestScanPoints = [];
    let latestMap = null;
    let selectedGoal = null;         // { x, y, yaw }
    let selectedInitialPose = null;
    let mapClickMode = "goal"; // "goal", "initialpose", or "crop"
    let goalDragStart   = null;  // { cx, cy } canvas coords at mousedown
    let goalDragCurrent = null;  // { cx, cy } canvas coords during drag
    let goalDragActive  = false; // true once drag threshold (8 px) exceeded
    let mapRenderMetrics = null;
    let cachedOffscreenMap = null;
    let currentRobotPose = null;
    let robotTrail = [];
    let currentNavPath = [];
    let cropRect = null; // { x, y, width, height } in image pixel coordinates
    let cropDragStart = null;
    let activeSavedMapName = null;
    let isLiveRosMap = false;

    const modeGoalBtn = document.getElementById("modeGoalBtn");
    const modeInitialPoseBtn = document.getElementById("modeInitialPoseBtn");
    const modeCropBtn = document.getElementById("modeCropBtn");
    const cropControls = document.getElementById("cropControls");
    const cropInfo = document.getElementById("cropInfo");
    const applyCropBtn = document.getElementById("applyCropBtn");
    const saveCropAsBtn = document.getElementById("saveCropAsBtn");
    const cancelCropBtn = document.getElementById("cancelCropBtn");
    const mapSelect = document.getElementById("mapSelect");
    const refreshMapsBtn = document.getElementById("refreshMapsBtn");
    const deleteMapBtn = document.getElementById("deleteMapBtn");
    const activeMapInfo = document.getElementById("activeMapInfo");

    function updateCropButtons() {
        const valid = Boolean(cropRect && cropRect.width >= 5 && cropRect.height >= 5);
        if (applyCropBtn) applyCropBtn.disabled = !valid;
        if (saveCropAsBtn) saveCropAsBtn.disabled = !valid;
        if (cropInfo) {
            if (valid && latestMap?.info) {
                const res = latestMap.info.resolution || 0.05;
                cropInfo.textContent = `Selection: ${cropRect.width} × ${cropRect.height} px (${(cropRect.width * res).toFixed(2)}m × ${(cropRect.height * res).toFixed(2)}m) from (${cropRect.x}, ${cropRect.y})`;
            } else {
                cropInfo.textContent = "Drag a rectangle on the map to select the region to keep.";
            }
        }
    }

    function setMapMode(mode) {
        mapClickMode = mode;
        const inactiveBg = "#1e293b";
        const inactiveFg = "#94a3b8";

        if (modeGoalBtn) {
            modeGoalBtn.style.background = mode === "goal" ? "#2563eb" : inactiveBg;
            modeGoalBtn.style.color = mode === "goal" ? "white" : inactiveFg;
        }
        if (modeInitialPoseBtn) {
            modeInitialPoseBtn.style.background = mode === "initialpose" ? "#059669" : inactiveBg;
            modeInitialPoseBtn.style.color = mode === "initialpose" ? "white" : inactiveFg;
        }
        if (modeCropBtn) {
            modeCropBtn.style.background = mode === "crop" ? "#d97706" : inactiveBg;
            modeCropBtn.style.color = mode === "crop" ? "white" : inactiveFg;
        }
        if (cropControls) {
            cropControls.style.display = mode === "crop" ? "flex" : "none";
        }
        if (mode !== "crop") {
            cropRect = null;
            cropDragStart = null;
            updateCropButtons();
        }
        if (latestMap) drawOccupancyMap();
    }

    modeGoalBtn?.addEventListener("click", () => setMapMode("goal"));
    modeInitialPoseBtn?.addEventListener("click", () => setMapMode("initialpose"));
    modeCropBtn?.addEventListener("click", () => setMapMode("crop"));
    cancelCropBtn?.addEventListener("click", () => setMapMode("goal"));

    if (scanContainer) {
        scanContainer.innerHTML = "";
        const canvas = document.createElement("canvas");
        canvas.width = 900;
        canvas.height = 600;
        canvas.style.width = "100%";
        canvas.style.height = "100%";
        canvas.style.display = "block";
        scanContainer.appendChild(canvas);

        const ctx = canvas.getContext("2d");

        function drawScan() {
            ctx.clearRect(0, 0, canvas.width, canvas.height);
            ctx.fillStyle = "#07111f";
            ctx.fillRect(0, 0, canvas.width, canvas.height);

            const cx = canvas.width / 2;
            const cy = canvas.height / 2;
            const scale = 16;

            ctx.strokeStyle = "#23384d";
            ctx.lineWidth = 1;

            for (let r = 100; r <= 400; r += 100) {
                ctx.beginPath();
                ctx.arc(cx, cy, r, 0, Math.PI * 2);
                ctx.stroke();

                ctx.fillStyle = "#718096";
                ctx.font = "12px sans-serif";
                ctx.fillText(`${Math.round(r / scale)} m`, cx + r + 5, cy);
            }

            ctx.beginPath();
            ctx.moveTo(cx, 0); ctx.lineTo(cx, canvas.height);
            ctx.moveTo(0, cy); ctx.lineTo(canvas.width, cy);
            ctx.stroke();

            ctx.fillStyle = "#38bdf8";
            latestScanPoints.forEach(point => {
                const x = cx + point.x * scale;
                const y = cy - point.y * scale;
                if (x < 0 || x > canvas.width || y < 0 || y > canvas.height) return;
                ctx.beginPath();
                ctx.arc(x, y, 2.5, 0, Math.PI * 2);
                ctx.fill();
            });

            // Center robot marker
            ctx.fillStyle = "#34d399";
            ctx.beginPath();
            ctx.arc(cx, cy, 7, 0, Math.PI * 2);
            ctx.fill();

            ctx.fillStyle = "#e2e8f0";
            ctx.font = "13px sans-serif";
            ctx.fillText("LIVE LIDAR SCAN", 20, 30);
        }

        function buildOccupancyCache(map) {
            const info = map.info;
            const width = info.width;
            const height = info.height;
            const values = map.data;

            if (!width || !height || values.length !== width * height) return null;

            const offscreen = document.createElement("canvas");
            offscreen.width = width;
            offscreen.height = height;
            const offCtx = offscreen.getContext("2d");
            const image = offCtx.createImageData(width, height);

            for (let y = 0; y < height; y++) {
                for (let x = 0; x < width; x++) {
                    const srcIdx = y * width + x;
                    const tgtIdx = ((height - 1 - y) * width + x) * 4;
                    const val = values[srcIdx];

                    let shade;
                    if (val < 0) shade = 100;         // Unknown space
                    else if (val >= 65) shade = 20;     // Occupied obstacle
                    else if (val <= 25) shade = 235;    // Free navigable space
                    else shade = Math.round(235 - (val / 100) * 215);

                    image.data[tgtIdx] = shade;
                    image.data[tgtIdx + 1] = shade;
                    image.data[tgtIdx + 2] = shade;
                    image.data[tgtIdx + 3] = 255;
                }
            }

            offCtx.putImageData(image, 0, 0);
            return offscreen;
        }

        // Draw a goal arrow (circle + direction arrow) at canvas (gx, gy) with ROS yaw
        function drawGoalArrow(ctx, gx, gy, yaw, color, label) {
            const ARM = 32, HEAD = 10, HEAD_ANGLE = 0.42;
            // canvas: +x right, +y down — ROS: +x right, +y up → flip y
            const ex = gx + Math.cos(yaw) * ARM;
            const ey = gy - Math.sin(yaw) * ARM;
            const ang = Math.atan2(ey - gy, ex - gx);

            ctx.save();
            ctx.strokeStyle = color;
            ctx.fillStyle = color;
            ctx.lineWidth = 3;

            // shaft
            ctx.beginPath();
            ctx.moveTo(gx, gy);
            ctx.lineTo(ex, ey);
            ctx.stroke();

            // arrowhead
            ctx.beginPath();
            ctx.moveTo(ex, ey);
            ctx.lineTo(ex - HEAD * Math.cos(ang - HEAD_ANGLE), ey - HEAD * Math.sin(ang - HEAD_ANGLE));
            ctx.lineTo(ex - HEAD * Math.cos(ang + HEAD_ANGLE), ey - HEAD * Math.sin(ang + HEAD_ANGLE));
            ctx.closePath();
            ctx.fill();

            // base circle
            ctx.beginPath();
            ctx.arc(gx, gy, 7, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = "#ffffff";
            ctx.lineWidth = 1.5;
            ctx.stroke();

            if (label) {
                ctx.fillStyle = "#ffffff";
                ctx.font = "bold 11px sans-serif";
                ctx.fillText(label, gx + 12, gy - 10);
            }
            ctx.restore();
        }

        function drawOccupancyMap() {
            if (!latestMap || !cachedOffscreenMap) return;

            const info = latestMap.info;
            const width = info.width;
            const height = info.height;

            ctx.clearRect(0, 0, canvas.width, canvas.height);
            ctx.fillStyle = "#07111f";
            ctx.fillRect(0, 0, canvas.width, canvas.height);

            const padding = 30;
            const scale = Math.min(
                (canvas.width - padding * 2) / width,
                (canvas.height - padding * 2) / height
            );

            const drawWidth = width * scale;
            const drawHeight = height * scale;
            const drawX = (canvas.width - drawWidth) / 2;
            const drawY = (canvas.height - drawHeight) / 2;

            mapRenderMetrics = { drawX, drawY, drawWidth, drawHeight, scale, width, height, info };

            ctx.imageSmoothingEnabled = false;
            ctx.drawImage(cachedOffscreenMap, drawX, drawY, drawWidth, drawHeight);

            ctx.strokeStyle = "#38bdf8";
            ctx.lineWidth = 1.5;
            ctx.strokeRect(drawX, drawY, drawWidth, drawHeight);

            // 1. Draw Nav2 Planned Path
            if (currentNavPath.length > 1) {
                ctx.save();
                ctx.strokeStyle = "#38bdf8";
                ctx.lineWidth = 3;
                ctx.setLineDash([6, 4]);
                ctx.beginPath();
                currentNavPath.forEach((pt, idx) => {
                    const gx = (pt.x - info.origin.position.x) / info.resolution;
                    const gy = (pt.y - info.origin.position.y) / info.resolution;
                    const px = drawX + gx * scale;
                    const py = drawY + (height - 1 - gy) * scale;
                    if (idx === 0) ctx.moveTo(px, py);
                    else ctx.lineTo(px, py);
                });
                ctx.stroke();
                ctx.restore();
            }

            // 2. Draw Robot Breadcrumb Trajectory History
            if (robotTrail.length > 1) {
                ctx.save();
                ctx.strokeStyle = "rgba(52, 211, 153, 0.45)";
                ctx.lineWidth = 2;
                ctx.beginPath();
                robotTrail.forEach((pt, idx) => {
                    const gx = (pt.x - info.origin.position.x) / info.resolution;
                    const gy = (pt.y - info.origin.position.y) / info.resolution;
                    const px = drawX + gx * scale;
                    const py = drawY + (height - 1 - gy) * scale;
                    if (idx === 0) ctx.moveTo(px, py);
                    else ctx.lineTo(px, py);
                });
                ctx.stroke();
                ctx.restore();
            }

            // 3. Draw User Selected Navigation Goal Pin
            if (selectedGoal) {
                const goalGridX = (selectedGoal.x - info.origin.position.x) / info.resolution;
                const goalGridY = (selectedGoal.y - info.origin.position.y) / info.resolution;
                const gx = drawX + goalGridX * scale;
                const gy = drawY + (height - 1 - goalGridY) * scale;
                const yaw = selectedGoal.yaw || 0.0;
                drawGoalArrow(ctx, gx, gy, yaw, "#fb7185",
                    `GOAL ${(yaw * 180 / Math.PI).toFixed(0)}°`);
            }

            // Live drag arrow preview (before mouseup)
            if (goalDragActive && goalDragStart && goalDragCurrent && mapClickMode !== "crop") {
                const dx = goalDragCurrent.cx - goalDragStart.cx;
                const dy = goalDragCurrent.cy - goalDragStart.cy;
                const previewYaw = Math.atan2(-dy, dx);
                const previewColor = mapClickMode === "initialpose"
                    ? "rgba(16,185,129,0.6)"
                    : "rgba(251,113,133,0.55)";
                drawGoalArrow(ctx, goalDragStart.cx, goalDragStart.cy,
                    previewYaw, previewColor, null);
            }

            // 3b. Draw Selected Initial Pose marker if set
            if (selectedInitialPose) {
                const initGridX = (selectedInitialPose.x - info.origin.position.x) / info.resolution;
                const initGridY = (selectedInitialPose.y - info.origin.position.y) / info.resolution;
                const ix = drawX + initGridX * scale;
                const iy = drawY + (height - 1 - initGridY) * scale;
                const iyaw = selectedInitialPose.yaw || 0.0;
                drawGoalArrow(ctx, ix, iy, iyaw, "#10b981",
                    `POSE ${(iyaw * 180 / Math.PI).toFixed(0)}°`);
            }

            // 4. Draw Live Robot Position, Heading, and Forks
            if (currentRobotPose) {
                const rGridX = (currentRobotPose.x - info.origin.position.x) / info.resolution;
                const rGridY = (currentRobotPose.y - info.origin.position.y) / info.resolution;
                const rx = drawX + rGridX * scale;
                const ry = drawY + (height - 1 - rGridY) * scale;
                const yaw = currentRobotPose.yaw;

                ctx.save();
                ctx.translate(rx, ry);
                // base_link +X = physical back (lidar TF=π convention).
                // Rotate by (-yaw + π) so the drawn forks point toward physical fork (AMCL -X).
                ctx.rotate(-yaw + Math.PI);

                // Robot body (green chassis)
                ctx.fillStyle = "#10b981";
                ctx.strokeStyle = "#ffffff";
                ctx.lineWidth = 2;
                ctx.fillRect(-12, -8, 24, 16);
                ctx.strokeRect(-12, -8, 24, 16);

                // Fork tines at +X end (now pointing toward physical fork direction)
                ctx.fillStyle = "#f59e0b";
                ctx.fillRect(12, -7, 9, 3);
                ctx.fillRect(12, 4, 9, 3);

                // Heading line (points toward physical fork direction)
                ctx.strokeStyle = "#38bdf8";
                ctx.lineWidth = 2.5;
                ctx.beginPath();
                ctx.moveTo(0, 0);
                ctx.lineTo(20, 0);
                ctx.stroke();

                ctx.restore();

                // Robot live coordinate badge
                ctx.fillStyle = "#34d399";
                ctx.font = "bold 11px sans-serif";
                ctx.fillText(`FORKLIFT (${currentRobotPose.x.toFixed(2)}, ${currentRobotPose.y.toFixed(2)})`, rx + 14, ry - 14);
            }

            // 5. Draw Crop Selection Overlay if in Crop Mode
            if (mapClickMode === "crop" && cropRect && cropRect.width > 0 && cropRect.height > 0) {
                const cx = drawX + cropRect.x * scale;
                const cy = drawY + cropRect.y * scale;
                const cw = cropRect.width * scale;
                const ch = cropRect.height * scale;

                ctx.save();
                ctx.fillStyle = "rgba(0, 0, 0, 0.55)";
                ctx.fillRect(drawX, drawY, drawWidth, cy - drawY);
                ctx.fillRect(drawX, cy + ch, drawWidth, (drawY + drawHeight) - (cy + ch));
                ctx.fillRect(drawX, cy, cx - drawX, ch);
                ctx.fillRect(cx + cw, cy, (drawX + drawWidth) - (cx + cw), ch);

                ctx.strokeStyle = "#f59e0b";
                ctx.lineWidth = 2;
                ctx.setLineDash([6, 4]);
                ctx.strokeRect(cx, cy, cw, ch);
                ctx.setLineDash([]);

                ctx.fillStyle = "#fde68a";
                ctx.font = "bold 12px sans-serif";
                ctx.fillText(`${cropRect.width}×${cropRect.height} px`, cx + 6, Math.max(cy - 6, 16));
                ctx.restore();
            }

            // Header titles
            ctx.fillStyle = "#e2e8f0";
            ctx.font = "14px sans-serif";
            ctx.fillText(`OCCUPANCY MAP | ${width} × ${height} (${info.resolution}m/cell)`, 20, 25);
            ctx.font = "12px sans-serif";
            ctx.fillStyle = "#94a3b8";
            ctx.fillText(
                mapClickMode === "crop"
                    ? "✂️ Mode: Drag a rectangle on the map to crop"
                    : mapClickMode === "initialpose"
                        ? "📍 Mode: Click & drag to set ROBOT INITIAL POSE + heading (AMCL Relocalize)"
                        : "🎯 Mode: Click & drag to set AUTONOMOUS GOAL — drag direction = final heading",
                20, 45
            );
        }

        function refreshDisplay() {
            if (latestMap) drawOccupancyMap();
            else drawScan();
        }

        function clientToImagePixel(clientX, clientY) {
            const rect = canvas.getBoundingClientRect();
            const canvasX = (clientX - rect.left) * (canvas.width / rect.width);
            const canvasY = (clientY - rect.top) * (canvas.height / rect.height);
            const m = mapRenderMetrics;
            const px = Math.max(0, Math.min(m.width, (canvasX - m.drawX) / m.scale));
            const py = Math.max(0, Math.min(m.height, (canvasY - m.drawY) / m.scale));
            return { px, py };
        }

        canvas.addEventListener("mousedown", event => {
            const rect = canvas.getBoundingClientRect();
            const cx = (event.clientX - rect.left) * (canvas.width / rect.width);
            const cy = (event.clientY - rect.top) * (canvas.height / rect.height);

            if (mapClickMode === "crop") {
                if (!mapRenderMetrics || !latestMap) return;
                const pt = clientToImagePixel(event.clientX, event.clientY);
                cropDragStart = pt;
                cropRect = { x: Math.round(pt.px), y: Math.round(pt.py), width: 0, height: 0 };
                updateCropButtons();
                drawOccupancyMap();
            } else {
                // goal / initialpose: start potential drag for orientation
                goalDragStart   = { cx, cy };
                goalDragCurrent = { cx, cy };
                goalDragActive  = false;
            }
        });

        canvas.addEventListener("mousemove", event => {
            const rect = canvas.getBoundingClientRect();
            const cx = (event.clientX - rect.left) * (canvas.width / rect.width);
            const cy = (event.clientY - rect.top) * (canvas.height / rect.height);

            if (mapClickMode === "crop") {
                if (!cropDragStart || !mapRenderMetrics || !latestMap) return;
                const cur = clientToImagePixel(event.clientX, event.clientY);
                const x = Math.round(Math.min(cropDragStart.px, cur.px));
                const y = Math.round(Math.min(cropDragStart.py, cur.py));
                const width  = Math.round(Math.abs(cur.px - cropDragStart.px));
                const height = Math.round(Math.abs(cur.py - cropDragStart.py));
                cropRect = { x, y, width, height };
                updateCropButtons();
                drawOccupancyMap();
            } else if (goalDragStart) {
                const dx = cx - goalDragStart.cx;
                const dy = cy - goalDragStart.cy;
                if (Math.hypot(dx, dy) > 8) {
                    goalDragActive  = true;
                    goalDragCurrent = { cx, cy };
                    refreshDisplay();
                }
            }
        });

        window.addEventListener("mouseup", event => {
            if (cropDragStart) {
                cropDragStart = null;
                updateCropButtons();
                return;
            }

            if (!goalDragStart) return;
            const start   = goalDragStart;
            const current = goalDragCurrent;
            const wasDrag = goalDragActive;
            goalDragStart   = null;
            goalDragCurrent = null;
            goalDragActive  = false;

            if (!mapRenderMetrics || !latestMap) return;
            const m = mapRenderMetrics;

            // Guard: ignore clicks outside the map image area
            if (start.cx < m.drawX || start.cx > m.drawX + m.drawWidth ||
                    start.cy < m.drawY || start.cy > m.drawY + m.drawHeight) return;

            const pixelX = (start.cx - m.drawX) / m.scale;
            const pixelY = (start.cy - m.drawY) / m.scale;
            const worldX = m.info.origin.position.x + pixelX * m.info.resolution;
            const worldY = m.info.origin.position.y + (m.height - 1 - pixelY) * m.info.resolution;

            // Yaw: computed from drag direction, or from text field on a bare click
            let yaw;
            if (wasDrag) {
                // canvas +y = screen down = ROS -y, so flip dy
                yaw = Math.atan2(-(current.cy - start.cy), current.cx - start.cx);
            } else {
                const fieldId = mapClickMode === "initialpose" ? "init-yaw" : "nav-yaw";
                yaw = parseFloat(document.getElementById(fieldId)?.value) || 0.0;
            }

            if (mapClickMode === "initialpose") {
                selectedInitialPose = { x: worldX, y: worldY, yaw };
                const initX   = document.getElementById("init-x");
                const initY   = document.getElementById("init-y");
                const initYaw = document.getElementById("init-yaw");
                if (initX)   initX.value   = worldX.toFixed(2);
                if (initY)   initY.value   = worldY.toFixed(2);
                if (initYaw) initYaw.value = yaw.toFixed(2);
                publishInitialPose(worldX, worldY, yaw);
            } else {
                selectedGoal = { x: worldX, y: worldY, yaw };
                const navX   = document.getElementById("nav-x");
                const navY   = document.getElementById("nav-y");
                const navYaw = document.getElementById("nav-yaw");
                if (navX)   navX.value   = worldX.toFixed(2);
                if (navY)   navY.value   = worldY.toFixed(2);
                if (navYaw) navYaw.value = yaw.toFixed(2);
                if (navGoalStatus) {
                    const deg = (yaw * 180 / Math.PI).toFixed(0);
                    navGoalStatus.textContent =
                        `TARGET: (${worldX.toFixed(1)}, ${worldY.toFixed(1)}) → ${deg}°`;
                    navGoalStatus.style.color = "#38bdf8";
                }
            }
            refreshDisplay();
        });

        // -----------------------------------------------------------------------
        // ROS Subscriptions: LiDAR, Map, AMCL Pose, Planned Path, Odometry
        // -----------------------------------------------------------------------
        const scanTopic = new ROSLIB.Topic({
            ros: ros,
            name: "/scan",
            messageType: "sensor_msgs/msg/LaserScan"
        });

        scanTopic.subscribe(message => {
            const points = [];
            for (let i = 0; i < message.ranges.length; i++) {
                const d = message.ranges[i];
                if (!Number.isFinite(d) || d < message.range_min || d > message.range_max) continue;
                const angle = message.angle_min + i * message.angle_increment;
                points.push({ x: d * Math.cos(angle), y: d * Math.sin(angle) });
            }
            latestScanPoints = points;
            if (!latestMap) {
                drawScan();
                if (mapStatus) mapStatus.textContent = "LIVE LIDAR SCAN";
            }
        });

        const mapTopic = new ROSLIB.Topic({
            ros: ros,
            name: "/map",
            messageType: "nav_msgs/msg/OccupancyGrid",
            qos: {
                durability: "transient_local",
                reliability: "reliable",
                history: "keep_last",
                depth: 1
            }
        });

        // The saved map the user selected/cropped. A /map from ROS that doesn't
        // match it is stale (old map_server / leftover SLAM) unless we are mapping.
        let lastMapSyncReq = 0;
        function sameMapGeometry(info, saved) {
            const res = saved.resolution;
            return info.width === saved.width && info.height === saved.height &&
                   Math.abs(info.resolution - res) < 1e-6 &&
                   Math.abs(info.origin.position.x - saved.origin.x) < res / 2 &&
                   Math.abs(info.origin.position.y - saved.origin.y) < res / 2;
        }

        mapTopic.subscribe(message => {
            const saved = window._activeSavedMapInfo;
            if (!window._slamMapping && saved && !sameMapGeometry(message.info, saved)) {
                if (mapStatus) {
                    mapStatus.textContent = "STALE ROS MAP IGNORED · SYNCING";
                    mapStatus.style.color = "#f59e0b";
                }
                if (Date.now() - lastMapSyncReq > 30000) {
                    lastMapSyncReq = Date.now();
                    fetch("/api/maps/sync", { method: "POST" }).catch(() => {});
                }
                return;
            }
            isLiveRosMap = true;
            latestMap = message;
            cachedOffscreenMap = buildOccupancyCache(message);
            refreshDisplay();
            if (mapStatus) {
                mapStatus.textContent = "SLAM MAP LIVE";
                mapStatus.style.color = "#34d399";
            }
        });

        window.__renderSavedMap = (mapData) => {
            const img = new Image();
            img.onload = () => {
                const offscreen = document.createElement("canvas");
                offscreen.width = mapData.info.width;
                offscreen.height = mapData.info.height;
                const offCtx = offscreen.getContext("2d");
                offCtx.drawImage(img, 0, 0);

                cachedOffscreenMap = offscreen;
                // Share map data with ArUco Registry section
                window._navMapState = { offscreen, info: mapData.info };
                if (typeof window._onNavMapLoaded === 'function') window._onNavMapLoaded();
                latestMap = {
                    info: {
                        width: mapData.info.width,
                        height: mapData.info.height,
                        resolution: mapData.info.resolution,
                        origin: {
                            position: {
                                x: mapData.info.origin.x,
                                y: mapData.info.origin.y,
                                z: 0
                            }
                        }
                    }
                };
                drawOccupancyMap();
                if (mapStatus) {
                    mapStatus.textContent = `SAVED: ${mapData.name}`;
                    mapStatus.style.color = "#38bdf8";
                }
            };
            img.src = mapData.image_data_url;
        };

        // AMCL Robot Pose Subscription (Primary Navigation Localization)
        const amclPoseTopic = new ROSLIB.Topic({
            ros: ros,
            name: "/amcl_pose",
            messageType: "geometry_msgs/msg/PoseWithCovarianceStamped"
        });

        amclPoseTopic.subscribe(message => {
            const pos = message.pose.pose.position;
            const ori = message.pose.pose.orientation;
            // Planar yaw from quaternion
            const yaw = 2 * Math.atan2(ori.z, ori.w);

            currentRobotPose = { x: pos.x, y: pos.y, yaw: yaw };

            // Append to breadcrumb trail if moved > 5cm
            const lastPt = robotTrail[robotTrail.length - 1];
            if (!lastPt || Math.hypot(pos.x - lastPt.x, pos.y - lastPt.y) > 0.05) {
                robotTrail.push({ x: pos.x, y: pos.y });
                if (robotTrail.length > 200) robotTrail.shift();
            }

            if (latestMap) drawOccupancyMap();
        });

        // Odometry Pose Subscription (Fallback during mapping before AMCL)
        const odomTopic = new ROSLIB.Topic({
            ros: ros,
            name: "/odom_rf2o",
            messageType: "nav_msgs/msg/Odometry"
        });

        odomTopic.subscribe(message => {
            // Only use odometry if AMCL is not active
            if (!currentRobotPose) {
                const pos = message.pose.pose.position;
                const ori = message.pose.pose.orientation;
                const yaw = 2 * Math.atan2(ori.z, ori.w);
                currentRobotPose = { x: pos.x, y: pos.y, yaw: yaw };

                const lastPt = robotTrail[robotTrail.length - 1];
                if (!lastPt || Math.hypot(pos.x - lastPt.x, pos.y - lastPt.y) > 0.05) {
                    robotTrail.push({ x: pos.x, y: pos.y });
                    if (robotTrail.length > 200) robotTrail.shift();
                }

                if (latestMap) drawOccupancyMap();
            }
        });

        // Nav2 Planned Global Path Subscription
        const planTopic = new ROSLIB.Topic({
            ros: ros,
            name: "/plan",
            messageType: "nav_msgs/msg/Path"
        });

        planTopic.subscribe(message => {
            if (message.poses && message.poses.length > 0) {
                currentNavPath = message.poses.map(p => ({
                    x: p.pose.position.x,
                    y: p.pose.position.y
                }));
            } else {
                currentNavPath = [];
            }
            if (latestMap) drawOccupancyMap();
        });

        drawScan();
    }

    // ---------------------------------------------------------------------------
    // 4. Live CSI Camera Stream Handling (Flask MJPEG on /api/camera/stream)
    // ---------------------------------------------------------------------------
    const cameraStatusTag = document.getElementById("cameraStatusTag");
    const cameraPlaceholderMsg = document.getElementById("cameraPlaceholderMsg");
    const camSensor0Btn = document.getElementById("camSensor0Btn");
    const camSensor1Btn = document.getElementById("camSensor1Btn");
    const camFlip180Btn = document.getElementById("camFlip180Btn");
    const camFlipHBtn = document.getElementById("camFlipHBtn");
    const camFlipNoneBtn = document.getElementById("camFlipNoneBtn");
    const camReconnectBtn = document.getElementById("camReconnectBtn");
    const camArucoBtn = document.getElementById("camArucoBtn");
    const markerIdEl = document.getElementById("markerId");
    const markerDistanceEl = document.getElementById("markerDistance");
    const detectionStatusEl = document.getElementById("detectionStatus");
    const boxTableBody = document.getElementById("boxTable");
    let currentArucoEnabled = true;
    const arucoActualCmInput = document.getElementById("arucoActualCm");
    const arucoCalibrateBtn = document.getElementById("arucoCalibrateBtn");
    const arucoMarkerCmEl = document.getElementById("arucoMarkerCm");
    const arucoCalibMsg = document.getElementById("arucoCalibMsg");

    async function calibrateArucoDistance() {
        const actual = parseFloat(arucoActualCmInput?.value);
        if (!(actual > 0)) {
            if (arucoCalibMsg) {
                arucoCalibMsg.textContent = "Enter the measured camera-to-marker distance in cm.";
                arucoCalibMsg.style.color = "#f87171";
            }
            return;
        }
        try {
            const resp = await fetch("/api/camera/aruco/calibrate", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ actual_cm: actual }),
            });
            const data = await resp.json();
            if (arucoCalibMsg) {
                arucoCalibMsg.textContent = data.success
                    ? `✓ Read ${data.measured_cm} cm → ${data.message}`
                    : `✗ ${data.error}`;
                arucoCalibMsg.style.color = data.success ? "#34d399" : "#f87171";
            }
            if (data.success && arucoMarkerCmEl) arucoMarkerCmEl.textContent = data.marker_cm;
        } catch (err) {
            if (arucoCalibMsg) {
                arucoCalibMsg.textContent = `✗ ${err}`;
                arucoCalibMsg.style.color = "#f87171";
            }
        }
    }
    let currentCamSensor = 0;
    let currentCamFlip = "180";
    let camRetryTimer = null;

    function updateCamButtons() {
        if (camSensor0Btn) {
            camSensor0Btn.style.background = currentCamSensor === 0 ? "#2563eb" : "#1e293b";
            camSensor0Btn.style.color = currentCamSensor === 0 ? "white" : "#94a3b8";
        }
        if (camSensor1Btn) {
            camSensor1Btn.style.background = currentCamSensor === 1 ? "#2563eb" : "#1e293b";
            camSensor1Btn.style.color = currentCamSensor === 1 ? "white" : "#94a3b8";
        }
        const flipBtns = [
            [camFlip180Btn, "180"],
            [camFlipHBtn, "hflip"],
            [camFlipNoneBtn, "none"],
        ];
        flipBtns.forEach(([btn, mode]) => {
            if (!btn) return;
            const active = currentCamFlip === mode;
            btn.style.background = active ? "#059669" : "#1e293b";
            btn.style.color = active ? "white" : "#94a3b8";
        });
    }

    function updateArucoButton() {
        if (!camArucoBtn) return;
        camArucoBtn.textContent = currentArucoEnabled ? "ArUco: ON" : "ArUco: OFF";
        camArucoBtn.style.background = currentArucoEnabled ? "#059669" : "#1e293b";
        camArucoBtn.style.color = currentArucoEnabled ? "white" : "#94a3b8";
    }

    async function toggleAruco() {
        currentArucoEnabled = !currentArucoEnabled;
        updateArucoButton();
        try {
            await fetch("/api/camera/select", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ aruco: currentArucoEnabled }),
            });
        } catch (_) {}
    }

    function fmtCm(v) {
        return typeof v === "number" ? `${v.toFixed(1)} cm` : "--";
    }

    function setBoxTableEmpty(msg) {
        if (!boxTableBody) return;
        boxTableBody.innerHTML = "";
        const tr = document.createElement("tr");
        const td = document.createElement("td");
        td.colSpan = 4;
        td.className = "empty";
        td.textContent = msg;
        tr.appendChild(td);
        boxTableBody.appendChild(tr);
    }

    function updateArucoUI(st) {
        if (arucoMarkerCmEl && typeof st.aruco_marker_cm === "number") {
            arucoMarkerCmEl.textContent = st.aruco_marker_cm;
        }
        if (typeof st.aruco_enabled === "boolean" && st.aruco_enabled !== currentArucoEnabled) {
            currentArucoEnabled = st.aruco_enabled;
            updateArucoButton();
        }
        const detections = Array.isArray(st.detections) ? st.detections : [];

        if (detections.length > 0) {
            const nearest = detections[0]; // server sorts nearest first
            if (markerIdEl) markerIdEl.textContent = detections.map(d => `#${d.id}`).join(", ");
            if (markerDistanceEl) markerDistanceEl.textContent = fmtCm(nearest.distance_cm);
            if (detectionStatusEl) {
                detectionStatusEl.textContent = `${detections.length} Detected`;
                detectionStatusEl.style.color = "#34d399";
            }
            if (boxTableBody) {
                boxTableBody.innerHTML = "";
                detections.forEach(d => {
                    const tr = document.createElement("tr");
                    let offset = "--";
                    if (typeof d.lateral_cm === "number") {
                        const side = d.lateral_cm >= 0 ? "R" : "L";
                        offset = `${Math.abs(d.lateral_cm).toFixed(1)} cm ${side} (${d.bearing_deg}°)`;
                    }
                    [`#${d.id}`, fmtCm(d.distance_cm), offset, "Detected"].forEach((text, i) => {
                        const td = document.createElement("td");
                        if (i === 0) {
                            const b = document.createElement("strong");
                            b.textContent = text;
                            td.appendChild(b);
                        } else if (i === 3) {
                            const span = document.createElement("span");
                            span.style.color = "#34d399";
                            span.style.fontWeight = "600";
                            span.textContent = text;
                            td.appendChild(span);
                        } else {
                            td.textContent = text;
                        }
                        tr.appendChild(td);
                    });
                    boxTableBody.appendChild(tr);
                });
            }
            return;
        }

        if (markerIdEl) markerIdEl.textContent = "--";
        if (markerDistanceEl) markerDistanceEl.textContent = "-- cm";
        let status = "Waiting";
        if (st.aruco_available === false) status = "Unavailable";
        else if (!currentArucoEnabled) status = "Paused";
        else if (st.streaming) status = "Scanning...";
        if (detectionStatusEl) {
            detectionStatusEl.textContent = status;
            detectionStatusEl.style.color = status === "Unavailable" ? "#f87171" : "";
            detectionStatusEl.title = st.aruco_error || "";
        }
        setBoxTableEmpty(st.aruco_available === false
            ? (st.aruco_error || "ArUco not available on server")
            : "No boxes detected");
    }

    async function setCameraFlip(mode) {
        currentCamFlip = mode;
        updateCamButtons();
        try {
            await fetch("/api/camera/select", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ flip: mode }),
            });
        } catch (_) {}
    }

    // Feed on/off: the MJPEG stream shares the phone hotspot with the ESP32
    // motor commands, so switching it off frees airtime for manual driving.
    // (The Jetson keeps the camera running while a mission/approach needs it.)
    let camFeedOn = localStorage.getItem("camFeedOn") !== "0";
    const camFeedBtn = document.getElementById("camFeedBtn");

    function updateCamFeedBtn() {
        if (!camFeedBtn) return;
        camFeedBtn.textContent = camFeedOn ? "📷 Feed: ON" : "📷 Feed: OFF";
        camFeedBtn.style.background = camFeedOn ? "#059669" : "#7f1d1d";
        camFeedBtn.style.color = camFeedOn ? "white" : "#fecaca";
    }

    function stopCameraStream() {
        if (camRetryTimer) { clearTimeout(camRetryTimer); camRetryTimer = null; }
        if (cameraFeed) cameraFeed.removeAttribute("src");   // closes the MJPEG connection
        if (cameraPlaceholder) cameraPlaceholder.style.display = "flex";
        if (cameraPlaceholderMsg) cameraPlaceholderMsg.textContent = "Camera feed paused, press 📷 Feed to resume";
        if (cameraStatusTag) {
            cameraStatusTag.textContent = "FEED OFF";
            cameraStatusTag.style.background = "#1e293b";
            cameraStatusTag.style.color = "#94a3b8";
        }
    }

    function toggleCamFeed() {
        camFeedOn = !camFeedOn;
        localStorage.setItem("camFeedOn", camFeedOn ? "1" : "0");
        updateCamFeedBtn();
        if (camFeedOn) startCameraStream(currentCamSensor);
        else stopCameraStream();
    }

    function startCameraStream(sensor = currentCamSensor) {
        if (!cameraFeed) return;
        currentCamSensor = sensor;
        updateCamButtons();
        if (!camFeedOn) { stopCameraStream(); return; }

        if (camRetryTimer) {
            clearTimeout(camRetryTimer);
            camRetryTimer = null;
        }

        if (cameraStatusTag) {
            cameraStatusTag.textContent = `CAM ${sensor}: CONNECTING`;
            cameraStatusTag.style.background = "#1e3a8a";
            cameraStatusTag.style.color = "#93c5fd";
        }
        if (cameraPlaceholderMsg) {
            cameraPlaceholderMsg.textContent = `Connecting to CSI sensor ${sensor}...`;
        }

        cameraFeed.src = `/api/camera/stream?sensor=${sensor}&flip=${currentCamFlip}&t=${Date.now()}`;
    }

    if (cameraFeed) {
        cameraFeed.style.display = "block";
        cameraFeed.style.width = "100%";
        cameraFeed.style.minHeight = "280px";
        cameraFeed.style.objectFit = "contain";

        cameraFeed.onload = () => {
            if (cameraPlaceholder) cameraPlaceholder.style.display = "none";
            if (cameraStatusTag) {
                cameraStatusTag.textContent = `LIVE · CAM ${currentCamSensor}`;
                cameraStatusTag.style.background = "#064e3b";
                cameraStatusTag.style.color = "#6ee7b7";
            }
        };

        cameraFeed.onerror = async () => {
            if (!camFeedOn) return;
            if (cameraPlaceholder) cameraPlaceholder.style.display = "flex";
            if (cameraStatusTag) {
                cameraStatusTag.textContent = `CAM ${currentCamSensor}: OFFLINE`;
                cameraStatusTag.style.background = "#7f1d1d";
                cameraStatusTag.style.color = "#fecaca";
            }
            try {
                const resp = await fetch("/api/camera/status");
                const st = await resp.json();
                if (cameraPlaceholderMsg) {
                    cameraPlaceholderMsg.textContent = st.error || `Waiting for CSI sensor ${currentCamSensor}...`;
                }
            } catch (_) {
                if (cameraPlaceholderMsg) {
                    cameraPlaceholderMsg.textContent = "Waiting for CSI camera stream...";
                }
            }
            if (!camRetryTimer) {
                camRetryTimer = setTimeout(() => startCameraStream(currentCamSensor), 4000);
            }
        };

        camSensor0Btn?.addEventListener("click", () => startCameraStream(0));
        camSensor1Btn?.addEventListener("click", () => startCameraStream(1));
        camFlip180Btn?.addEventListener("click", () => setCameraFlip("180"));
        camFlipHBtn?.addEventListener("click", () => setCameraFlip("hflip"));
        camFlipNoneBtn?.addEventListener("click", () => setCameraFlip("none"));
        camReconnectBtn?.addEventListener("click", () => startCameraStream(currentCamSensor));
        camFeedBtn?.addEventListener("click", toggleCamFeed);
        updateCamFeedBtn();
        camArucoBtn?.addEventListener("click", toggleAruco);
        arucoCalibrateBtn?.addEventListener("click", calibrateArucoDistance);

        setInterval(async () => {
            try {
                const resp = await fetch("/api/camera/status");
                const st = await resp.json();
                if (camFeedOn && st.streaming && cameraStatusTag) {
                    cameraStatusTag.textContent = `LIVE · CAM ${st.sensor_id} · ${st.fps} FPS`;
                    cameraStatusTag.style.background = "#064e3b";
                    cameraStatusTag.style.color = "#6ee7b7";
                }
                updateArucoUI(st);
            } catch (_) {}
        }, 1000);

        // Start on the server's configured sensor (CSI_SENSOR_ID env var, default 0)
        fetch("/api/camera/status")
            .then(r => r.json())
            .then(st => startCameraStream(st.sensor_id === 1 ? 1 : 0))
            .catch(() => startCameraStream(0));
    }

    // ---------------------------------------------------------------------------
    // 5. Mapping & Navigation API Requests
    // ---------------------------------------------------------------------------
    async function apiPost(endpoint, body = {}) {
        try {
            const response = await fetch(endpoint, {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify(body)
            });
            const result = await response.json();
            if (!response.ok || !result.success) {
                throw new Error(result.error || "Operation failed");
            }
            return result;
        } catch (err) {
            console.error("API Error:", err);
            alert("Error: " + err.message);
            return null;
        }
    }

    async function loadSavedMapPreview(name) {
        if (!name) return;
        try {
            const response = await fetch(`/api/maps/${encodeURIComponent(name)}/data`);
            const result = await response.json();
            if (!response.ok || !result.success) {
                throw new Error(result.error || "Failed to load map");
            }
            activeSavedMapName = result.name;
            window._activeSavedMapInfo = result.info;
            if (activeMapInfo) {
                activeMapInfo.textContent = `${result.info.width}×${result.info.height} px · ${result.info.resolution}m/px · origin (${result.info.origin.x.toFixed(2)}, ${result.info.origin.y.toFixed(2)})`;
            }
            if (typeof window.__renderSavedMap === "function") {
                window.__renderSavedMap(result);
            }
        } catch (err) {
            console.error("Load Map Error:", err);
        }
    }

    async function refreshMapList(loadPreview = true) {
        try {
            const response = await fetch("/api/maps");
            const result = await response.json();
            if (!response.ok || !result.success || !mapSelect) return;

            mapSelect.innerHTML = "";
            if (!result.maps || result.maps.length === 0) {
                const opt = document.createElement("option");
                opt.value = "";
                opt.textContent = "No saved maps yet";
                mapSelect.appendChild(opt);
                activeSavedMapName = null;
                if (activeMapInfo) activeMapInfo.textContent = "";
                return;
            }

            result.maps.forEach(m => {
                const opt = document.createElement("option");
                opt.value = m.name;
                opt.textContent = `${m.name} (${m.width}×${m.height})`;
                mapSelect.appendChild(opt);
            });

            const selected = result.active_map || result.maps[0].name;
            mapSelect.value = selected;
            activeSavedMapName = selected;

            if (loadPreview && !isLiveRosMap && selected) {
                await loadSavedMapPreview(selected);
            }
        } catch (err) {
            console.error("Map list error:", err);
        }
    }

    mapSelect?.addEventListener("change", async () => {
        const name = mapSelect.value;
        if (!name) return;
        const res = await apiPost("/api/maps/select", { name });
        if (res) {
            isLiveRosMap = false;
            cropRect = null;
            updateCropButtons();
            await loadSavedMapPreview(res.active_map);
        }
    });

    refreshMapsBtn?.addEventListener("click", () => refreshMapList(true));

    deleteMapBtn?.addEventListener("click", async () => {
        const name = mapSelect?.value;
        if (!name) return;
        if (!confirm(`Delete saved map '${name}' (.pgm and .yaml)?`)) return;
        try {
            const response = await fetch(`/api/maps/${encodeURIComponent(name)}`, { method: "DELETE" });
            const result = await response.json();
            if (!response.ok || !result.success) {
                throw new Error(result.error || "Delete failed");
            }
            isLiveRosMap = false;
            await refreshMapList(true);
        } catch (err) {
            alert("Error: " + err.message);
        }
    });

    async function submitCrop(saveAs = null) {
        const targetName = activeSavedMapName || mapSelect?.value;
        if (!targetName) {
            alert("Please save or select a map first before cropping.");
            return;
        }
        if (!cropRect || cropRect.width < 5 || cropRect.height < 5) {
            alert("Please drag a valid crop region on the map.");
            return;
        }
        const payload = {
            name: targetName,
            x: cropRect.x,
            y: cropRect.y,
            width: cropRect.width,
            height: cropRect.height,
        };
        if (saveAs) payload.save_as = saveAs;

        const res = await apiPost("/api/maps/crop", payload);
        if (res) {
            isLiveRosMap = false;
            setMapMode("goal");
            await refreshMapList(false);
            if (mapSelect) mapSelect.value = res.name;
            await loadSavedMapPreview(res.name);
            alert(`Cropped '${res.name}' (${res.width}×${res.height}) and updated YAML origin to [${res.origin[0]}, ${res.origin[1]}].`);
        }
    }

    applyCropBtn?.addEventListener("click", () => submitCrop(null));
    saveCropAsBtn?.addEventListener("click", () => {
        const current = activeSavedMapName || mapSelect?.value || "map";
        const newName = prompt("Save cropped map as:", `${current}_cropped`);
        if (newName && newName.trim()) {
            submitCrop(newName.trim());
        }
    });

    document.getElementById("startMapping")?.addEventListener("click", async () => {
        window._slamMapping = true;   // accept the live SLAM /map right away
        const res = await apiPost("/api/mapping/start");
        if (res) alert("Mapping started: LiDAR, TF, Odometry, and SLAM Toolbox active.");
    });

    document.getElementById("stopMapping")?.addEventListener("click", async () => {
        const res = await apiPost("/api/mapping/stop");
        if (res) alert("Mapping processes stopped.");
    });

    document.getElementById("saveMap")?.addEventListener("click", async () => {
        const defaultName = `map_${new Date().toISOString().slice(0, 16).replace(/[-:T]/g, "_")}`;
        const rawName = prompt("Enter a name for this map:", defaultName);
        if (rawName === null) return;

        const name = rawName.trim() || defaultName;
        try {
            let response = await fetch("/api/map/save", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ name })
            });
            let result = await response.json();

            if (response.status === 409 && result.exists) {
                if (!confirm(`Map '${result.name}' already exists. Overwrite it?`)) return;
                response = await fetch("/api/map/save", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({ name: result.name, overwrite: true })
                });
                result = await response.json();
            }

            if (!response.ok || !result.success) {
                throw new Error(result.error || "Failed to save map");
            }

            await refreshMapList(false);
            if (mapSelect) mapSelect.value = result.name;
            activeSavedMapName = result.name;
            alert(`Map '${result.name}' saved to:\n` + result.files.join("\n"));
        } catch (err) {
            console.error("Save Map Error:", err);
            alert("Error: " + err.message);
        }
    });

    refreshMapList(true);

    document.getElementById("startNav2")?.addEventListener("click", async () => {
        const res = await apiPost("/api/nav2/start");
        if (res) alert("Autonomous Nav2 stack & ESP32 velocity bridge started.");
    });

    document.getElementById("stopNav2")?.addEventListener("click", async () => {
        const res = await apiPost("/api/nav2/stop");
        if (res) alert("Nav2 stack stopped.");
    });

    document.getElementById("resetSystemBtn")?.addEventListener("click", async () => {
        if (!confirm("Stop all ROS nodes, kill duplicate processes, clear DDS shared memory, and delete the AMCL saved pose?\n\nYou will need to set the initial pose again after restarting.")) return;
        const res = await apiPost("/api/cleanup");
        if (res) alert("System reset complete.\n\nRemember to set the initial pose (drag arrow on the map toward the fork direction) before starting navigation.");
    });

    // Initial pose (2D Pose Estimate) dispatch
    async function publishInitialPose(x, y, yaw) {
        const initialPoseStatus = document.getElementById("initialPoseStatus");
        if (initialPoseStatus) {
            initialPoseStatus.textContent = `SETTING (${x.toFixed(2)}, ${y.toFixed(2)})...`;
            initialPoseStatus.style.background = "#854d0e";
        }

        // base_link +X = physical back (lidar TF=π), so AMCL needs yaw flipped 180°
        // relative to the user-visible fork direction they dragged or typed.
        const amclYaw = yaw + Math.PI;

        // 1. Publish directly via ROSLIB if connected
        try {
            const qz = Math.sin(amclYaw / 2.0);
            const qw = Math.cos(amclYaw / 2.0);
            const initialPoseTopic = new ROSLIB.Topic({
                ros: ros,
                name: "/initialpose",
                messageType: "geometry_msgs/msg/PoseWithCovarianceStamped"
            });
            const poseMsg = new ROSLIB.Message({
                header: { frame_id: "map" },
                pose: {
                    pose: {
                        position: { x: x, y: y, z: 0.0 },
                        orientation: { x: 0.0, y: 0.0, z: qz, w: qw }
                    },
                    covariance: [
                        0.25, 0, 0, 0, 0, 0,
                        0, 0.25, 0, 0, 0, 0,
                        0, 0, 0, 0, 0, 0,
                        0, 0, 0, 0, 0, 0,
                        0, 0, 0, 0, 0, 0,
                        0, 0, 0, 0, 0, 0.06
                    ]
                }
            });
            initialPoseTopic.publish(poseMsg);
        } catch (e) {
            console.warn("ROSLIB initialpose publish:", e);
        }

        // 2. Also publish via backend REST API fallback
        try {
            const res = await apiPost("/api/initialpose", { x, y, yaw: amclYaw });
            if (res && res.success) {
                if (initialPoseStatus) {
                    initialPoseStatus.textContent = `POSE: (${x.toFixed(2)}, ${y.toFixed(2)})`;
                    initialPoseStatus.style.background = "#064e3b";
                }
            }
        } catch (err) {
            console.error("Initial pose error:", err);
        }
    }

    document.getElementById("send-init-pose-btn")?.addEventListener("click", async () => {
        const x = parseFloat(document.getElementById("init-x").value) || 0.0;
        const y = parseFloat(document.getElementById("init-y").value) || 0.0;
        const yaw = parseFloat(document.getElementById("init-yaw").value) || 0.0;
        await publishInitialPose(x, y, yaw);
        alert(`Initial robot pose broadcast to AMCL:\nX = ${x.toFixed(2)} m\nY = ${y.toFixed(2)} m\nYaw = ${yaw.toFixed(2)} rad`);
    });

    // Autonomous goal dispatch
    document.getElementById("send-goal-btn")?.addEventListener("click", async () => {
        const x = parseFloat(document.getElementById("nav-x").value) || 0.0;
        const y = parseFloat(document.getElementById("nav-y").value) || 0.0;
        const yaw = parseFloat(document.getElementById("nav-yaw").value) || 0.0;

        const res = await apiPost("/api/navigate", { x, y, yaw });
        if (res) {
            if (navGoalStatus) {
                navGoalStatus.textContent = `NAVIGATING -> (${x.toFixed(1)}, ${y.toFixed(1)})`;
                navGoalStatus.style.color = "#34d399";
            }
        }
    });

    document.getElementById("cancel-goal-btn")?.addEventListener("click", async () => {
        const res = await apiPost("/api/navigate/cancel");
        if (res) {
            if (navGoalStatus) {
                navGoalStatus.textContent = "CANCELLED";
                navGoalStatus.style.color = "#fb7185";
            }
        }
    });

    // ---------------------------------------------------------------------------
    // 6. System Status Poller & ESP32 IP Configuration
    // ---------------------------------------------------------------------------
    const espIpInput = document.getElementById("espIpInput");
    const saveIpBtn = document.getElementById("saveIpBtn");

    saveIpBtn?.addEventListener("click", async () => {
        const newIp = espIpInput.value.trim();
        if (!newIp) return;
        const res = await apiPost("/api/config", { ip: newIp });
        if (res) alert(`ESP32 IP address updated to ${res.ip}`);
    });

    async function pollStatus() {
        try {
            const res = await fetch("/api/status");
            if (!res.ok) return;
            const data = await res.json();
            const procs = data.processes || {};

            // ESP32 Status
            if (data.esp32_online) {
                updateDot(espDot, espStatus, `ESP32: Connected (${data.esp32_ip})`, "ok");
                const mStatus = document.getElementById("espMotorStatus");
                if (mStatus) mStatus.textContent = "Online & Ready";
            } else {
                updateDot(espDot, espStatus, `ESP32: No Link (${data.esp32_ip})`, "err");
                const mStatus = document.getElementById("espMotorStatus");
                if (mStatus) mStatus.textContent = "Disconnected";
            }

            // LiDAR
            const lidarEl = document.getElementById("lidarStatus");
            if (lidarEl) lidarEl.textContent = procs.lidar ? "Running" : "Stopped";

            // Nav2
            const nav2El = document.getElementById("nav2Status");
            if (nav2El) nav2El.textContent = procs.navigation ? "Active" : "Inactive";

            // Mode
            window._slamMapping = !!data.mapping;
            const modeEl = document.getElementById("robotMode");
            if (modeEl) {
                if (data.navigating) modeEl.textContent = "Autonomous Nav2";
                else if (data.mapping) modeEl.textContent = "SLAM Mapping";
                else modeEl.textContent = "Manual RC";
            }
        } catch (e) {
            console.debug("Status poll:", e);
        }
    }

    pollStatus();
    setInterval(pollStatus, 2500);

    // ---------------------------------------------------------------------------
    // 7. Live System & Process Logs Viewer
    // ---------------------------------------------------------------------------
    const logsSection = document.getElementById("logsSection");
    const toggleLogsBtn = document.getElementById("toggleLogsBtn");
    const headerLogsBtn = document.getElementById("headerLogsBtn");
    const closeLogsBtn = document.getElementById("closeLogsBtn");
    const refreshLogsBtn = document.getElementById("refreshLogsBtn");
    const copyLogBtn = document.getElementById("copyLogBtn");
    const autoRefreshCheckbox = document.getElementById("autoRefreshLogs");
    const logTabs = document.querySelectorAll(".log-tab");
    const logContent = document.getElementById("logContent");
    const logHeaderTitle = document.getElementById("logHeaderTitle");
    const logLinesCount = document.getElementById("logLinesCount");

    let activeLogName = "slam";
    let logPollTimer = null;

    // debug: prefix → fetch from /api/logs/debug?name=...  otherwise /api/logs?name=...
    function isDebugLog(name) { return name.startsWith("debug:"); }
    function debugLogName(name) { return name.slice("debug:".length); }

    function logDisplayTitle(name) {
        if (!isDebugLog(name)) return `${name}.log — Real-time output`;
        const n = debugLogName(name);
        const labels = { nav_debug: "🧭 Nav Debug", esp32_net: "📡 ESP32 Network RTT", api_calls: "🔌 API Calls" };
        return `${labels[n] || n} — Live in-memory log`;
    }

    function openLogs(targetLog) {
        if (!logsSection) return;
        logsSection.style.display = "block";
        logsSection.scrollIntoView({ behavior: "smooth", block: "nearest" });
        if (targetLog) {
            activeLogName = targetLog;
            logTabs.forEach(tab => {
                tab.classList.toggle("active", tab.dataset.log === targetLog);
            });
        }
        fetchCurrentLog();
        startLogPolling();
    }

    function closeLogs() {
        if (!logsSection) return;
        logsSection.style.display = "none";
        stopLogPolling();
    }

    function toggleLogs() {
        if (!logsSection) return;
        if (logsSection.style.display === "none" || logsSection.style.display === "") {
            openLogs();
        } else {
            closeLogs();
        }
    }

    async function fetchCurrentLog() {
        if (!logContent) return;
        try {
            let url, data;
            if (isDebugLog(activeLogName)) {
                url = `/api/logs/debug?name=${encodeURIComponent(debugLogName(activeLogName))}&lines=200`;
            } else {
                url = `/api/logs?name=${encodeURIComponent(activeLogName)}&lines=120`;
            }
            const res = await fetch(url);
            data = await res.json();
            if (logHeaderTitle) logHeaderTitle.textContent = logDisplayTitle(activeLogName);
            if (data.success) {
                logContent.textContent = data.content || "(Log is currently empty)";
                if (logLinesCount) logLinesCount.textContent = `${data.lines} lines`;
            } else {
                logContent.textContent = data.content || data.error || "No log entries found.";
                if (logLinesCount) logLinesCount.textContent = "0 lines";
            }
            logContent.scrollTop = logContent.scrollHeight;
        } catch (err) {
            logContent.textContent = `Error loading ${activeLogName}: ${err.message}`;
        }
    }

    function startLogPolling() {
        stopLogPolling();
        // Debug logs refresh at 1 Hz (live); file logs at 2 s
        const interval = isDebugLog(activeLogName) ? 1000 : 2000;
        logPollTimer = setInterval(() => {
            if (logsSection && logsSection.style.display !== "none" && autoRefreshCheckbox && autoRefreshCheckbox.checked) {
                fetchCurrentLog();
            }
        }, interval);
    }

    function stopLogPolling() {
        if (logPollTimer) {
            clearInterval(logPollTimer);
            logPollTimer = null;
        }
    }

    toggleLogsBtn?.addEventListener("click", toggleLogs);
    headerLogsBtn?.addEventListener("click", toggleLogs);
    closeLogsBtn?.addEventListener("click", closeLogs);
    refreshLogsBtn?.addEventListener("click", fetchCurrentLog);

    copyLogBtn?.addEventListener("click", async () => {
        const text = logContent?.textContent || "";
        try {
            await navigator.clipboard.writeText(text);
            if (copyLogBtn) {
                const orig = copyLogBtn.textContent;
                copyLogBtn.textContent = "✓ Copied!";
                setTimeout(() => { copyLogBtn.textContent = orig; }, 1500);
            }
        } catch (_) {
            // Fallback for browsers without clipboard API
            const sel = window.getSelection();
            const range = document.createRange();
            range.selectNodeContents(logContent);
            sel.removeAllRanges();
            sel.addRange(range);
        }
    });

    logTabs.forEach(tab => {
        tab.addEventListener("click", () => {
            logTabs.forEach(t => t.classList.remove("active"));
            tab.classList.add("active");
            activeLogName = tab.dataset.log;
            stopLogPolling();      // reset interval for new tab type
            fetchCurrentLog();
            startLogPolling();
        });
    });

    console.log("Unified Forklift Robot Control Center script initialized.");

    // -------------------------------------------------------------------------
    // ArUco Auto-Approach
    // -------------------------------------------------------------------------
    const approachStartBtn  = document.getElementById("approachStartBtn");
    const approachStopBtn   = document.getElementById("approachStopBtn");
    const approachStateTag  = document.getElementById("approachStateTag");
    const approachPhaseEl   = document.getElementById("approachPhase");
    const approachDistEl    = document.getElementById("approachDist");
    const approachBearingEl = document.getElementById("approachBearing");
    const approachMsgEl     = document.getElementById("approachMsg");

    const STATE_COLORS = {
        IDLE:        { bg: "#1e293b", fg: "#94a3b8" },
        SEARCHING:   { bg: "#78350f", fg: "#fcd34d" },
        ALIGNING:    { bg: "#1e3a8a", fg: "#93c5fd" },
        APPROACHING: { bg: "#064e3b", fg: "#6ee7b7" },
        DONE:        { bg: "#064e3b", fg: "#6ee7b7" },
        STOPPED:     { bg: "#1e293b", fg: "#94a3b8" },
        FAILED:      { bg: "#7f1d1d", fg: "#fecaca" },
    };

    function updateApproachUI(d) {
        const state   = (d.state || "IDLE").toUpperCase();
        const running = !!d.running;
        const colors  = STATE_COLORS[state] || STATE_COLORS.IDLE;

        if (approachStateTag) {
            approachStateTag.textContent = state;
            approachStateTag.style.background = colors.bg;
            approachStateTag.style.color = colors.fg;
        }
        if (approachPhaseEl)   approachPhaseEl.textContent   = state;
        if (approachDistEl)    approachDistEl.textContent    = d.forward_cm != null ? `${d.forward_cm.toFixed(0)} cm` : "— cm";
        if (approachBearingEl) approachBearingEl.textContent = d.bearing_deg != null ? `${d.bearing_deg > 0 ? "+" : ""}${d.bearing_deg.toFixed(1)}°` : "—°";
        if (approachMsgEl)     approachMsgEl.textContent     = d.message || "";

        if (approachStartBtn) approachStartBtn.disabled = running;
        if (approachStopBtn)  approachStopBtn.disabled  = !running;
    }

    approachStartBtn?.addEventListener("click", async () => {
        const stopCm = parseFloat(document.getElementById("approachStopCm")?.value) || 15;
        const rawId  = document.getElementById("approachTargetId")?.value;
        const targetId = (rawId !== "" && rawId != null) ? Number(rawId) : null;
        try {
            const resp = await fetch("/api/approach/start", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ stop_cm: stopCm, target_id: targetId }),
            });
            updateApproachUI(await resp.json());
        } catch (e) {
            if (approachMsgEl) approachMsgEl.textContent = `Error: ${e}`;
        }
    });

    approachStopBtn?.addEventListener("click", async () => {
        try {
            const resp = await fetch("/api/approach/stop", { method: "POST" });
            updateApproachUI(await resp.json());
        } catch (e) {}
    });

    // Poll approach status at 5 Hz while running, 1 Hz otherwise
    let approachRunning = false;
    setInterval(async () => {
        try {
            const resp = await fetch("/api/approach/status");
            const d = await resp.json();
            updateApproachUI(d);
            approachRunning = !!d.running;
        } catch (_) {}
    }, 200);

    // -------------------------------------------------------------------------
    // Auto-Dock Pipeline
    // -------------------------------------------------------------------------
    const autoDockStartBtn    = document.getElementById("autoDockStartBtn");
    const autoDockStopBtn     = document.getElementById("autoDockStopBtn");
    const autoDockStateTag    = document.getElementById("autoDockStateTag");
    const autoDockPhaseEl     = document.getElementById("autoDockPhase");
    const autoDockNavInfoEl   = document.getElementById("autoDockNavInfo");
    const autoDockDistEl      = document.getElementById("autoDockDist");
    const autoDockBearingEl   = document.getElementById("autoDockBearing");
    const autoDockStopInfoEl  = document.getElementById("autoDockStopInfo");
    const autoDockMsgEl       = document.getElementById("autoDockMsg");
    const autoDockGoalDisplay = document.getElementById("autoDockGoalDisplay");

    const DOCK_STATE_COLORS = {
        IDLE:        { bg: "#1e293b", fg: "#94a3b8" },
        NAVIGATING:  { bg: "#1e3a8a", fg: "#93c5fd" },
        SEARCHING:   { bg: "#78350f", fg: "#fcd34d" },
        APPROACHING: { bg: "#064e3b", fg: "#6ee7b7" },
        ALIGNING:    { bg: "#1e3a8a", fg: "#93c5fd" },
        CENTERING:   { bg: "#312e81", fg: "#c4b5fd" },
        LIFTING:     { bg: "#7c2d12", fg: "#fdba74" },
        DONE:        { bg: "#064e3b", fg: "#6ee7b7" },
        STOPPED:     { bg: "#1e293b", fg: "#94a3b8" },
        FAILED:      { bg: "#7f1d1d", fg: "#fecaca" },
    };

    // Track when user just toggled flip so status poll doesn't overwrite it
    let _dockFlipPendingUntil = 0;

    function updateAutoDockUI(d) {
        const state   = (d.state || "IDLE").toUpperCase();
        const running = !!d.running;
        const colors  = DOCK_STATE_COLORS[state] || DOCK_STATE_COLORS.IDLE;

        if (autoDockStateTag) {
            autoDockStateTag.textContent = state;
            autoDockStateTag.style.background = colors.bg;
            autoDockStateTag.style.color = colors.fg;
        }
        if (autoDockPhaseEl) autoDockPhaseEl.textContent = state;
        if (autoDockMsgEl)   autoDockMsgEl.textContent   = d.message || "";

        // Sync flip toggle from backend (skip briefly after a local click)
        if (Date.now() > _dockFlipPendingUntil) {
            const cb = document.getElementById("autoDockFlipToggle");
            if (cb && d.flip_heading !== undefined && cb.checked !== !!d.flip_heading) {
                cb.checked = !!d.flip_heading;
            }
        }

        // Nav goal info + target ID
        const ng = d.nav_goal || {};
        if (autoDockNavInfoEl && ng.x != null) {
            const idSuffix = d.target_id != null ? ` · ID ${d.target_id}` : " · any ID";
            autoDockNavInfoEl.textContent = `(${ng.x.toFixed(1)}, ${ng.y.toFixed(1)})${idSuffix}`;
        }

        // ArUco telemetry (from nested approach status)
        const ap = d.approach || {};
        if (autoDockDistEl)    autoDockDistEl.textContent    = ap.forward_cm    != null ? `${ap.forward_cm.toFixed(0)} cm`    : "— cm";
        if (autoDockBearingEl) autoDockBearingEl.textContent = ap.bearing_deg   != null ? `${ap.bearing_deg > 0 ? "+" : ""}${ap.bearing_deg.toFixed(1)}°` : "—°";
        if (autoDockStopInfoEl) autoDockStopInfoEl.textContent = d.stop_cm != null ? `${d.stop_cm} cm` : "— cm";

        if (autoDockStartBtn) autoDockStartBtn.disabled = running;
        if (autoDockStopBtn)  autoDockStopBtn.disabled  = !running;
    }

    // Keep goal display in sync with the nav goal inputs on the navigation panel
    function syncAutoDockGoalDisplay() {
        const x   = parseFloat(document.getElementById("nav-x")?.value);
        const y   = parseFloat(document.getElementById("nav-y")?.value);
        const yaw = parseFloat(document.getElementById("nav-yaw")?.value);
        if (autoDockGoalDisplay) {
            if (!isNaN(x) && !isNaN(y)) {
                const deg = isNaN(yaw) ? 0 : (yaw * 180 / Math.PI).toFixed(0);
                autoDockGoalDisplay.textContent = `X ${x.toFixed(2)} m, Y ${y.toFixed(2)} m, ${deg}°`;
            } else {
                autoDockGoalDisplay.textContent = "— not set —";
            }
        }
    }

    // Update goal display whenever nav inputs change
    ["nav-x", "nav-y", "nav-yaw"].forEach(id => {
        document.getElementById(id)?.addEventListener("input", syncAutoDockGoalDisplay);
        document.getElementById(id)?.addEventListener("change", syncAutoDockGoalDisplay);
    });
    syncAutoDockGoalDisplay();

    // Flip heading toggle — POST to backend immediately on change
    document.getElementById("autoDockFlipToggle")?.addEventListener("change", async (e) => {
        _dockFlipPendingUntil = Date.now() + 1500;
        try {
            const r = await fetch("/api/autodock/flip", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ flip_heading: e.target.checked }),
            });
            updateAutoDockUI(await r.json());
        } catch (err) { console.error("autodock flip:", err); }
    });

    autoDockStartBtn?.addEventListener("click", async () => {
        const x          = parseFloat(document.getElementById("nav-x")?.value) || 0.0;
        const y          = parseFloat(document.getElementById("nav-y")?.value) || 0.0;
        const yaw        = parseFloat(document.getElementById("nav-yaw")?.value) || 0.0;
        const stopCm     = parseFloat(document.getElementById("autoDockStopCm")?.value) || 11.0;
        const earlyCm    = parseFloat(document.getElementById("autoDockEarlyCm")?.value) || 150.0;
        const rawId      = document.getElementById("autoDockTargetId")?.value?.trim();
        const target_id  = rawId !== "" && rawId != null ? parseInt(rawId, 10) : null;

        if (x === 0 && y === 0) {
            if (!confirm("Nav goal is (0, 0). Did you set a goal on the map?")) return;
        }

        try {
            const resp = await fetch("/api/autodock/start", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ x, y, yaw, stop_cm: stopCm, early_cm: earlyCm,
                                       target_id }),
            });
            updateAutoDockUI(await resp.json());
        } catch (e) {
            if (autoDockMsgEl) autoDockMsgEl.textContent = `Error: ${e}`;
        }
    });

    autoDockStopBtn?.addEventListener("click", async () => {
        try {
            const resp = await fetch("/api/autodock/stop", { method: "POST" });
            updateAutoDockUI(await resp.json());
        } catch (_) {}
    });

    // Poll at 5 Hz
    setInterval(async () => {
        try {
            const resp = await fetch("/api/autodock/status");
            updateAutoDockUI(await resp.json());
            syncAutoDockGoalDisplay();
        } catch (_) {}
    }, 200);

    // -------------------------------------------------------------------------
    // Mission Control — Pick & Place
    // -------------------------------------------------------------------------
    const missionStartBtn  = document.getElementById("missionStartBtn");
    const missionResumeBtn = document.getElementById("missionResumeBtn");
    const missionStopBtn   = document.getElementById("missionStopBtn");
    const missionStateTag = document.getElementById("missionStateTag");
    const missionMsgEl    = document.getElementById("missionMsg");

    // 8 fine-grained substeps — derived from (mission.step + approach.state)
    // substep 0–3: source side  |  substep 4–7: dest side
    const SUBSTEP_LABELS = [
        "Going to Source",   // 0
        "Source Detected",   // 1
        "Aligning Source",   // 2
        "Raising Fork",      // 3
        "Going to Dest",     // 4
        "Dest Detected",     // 5
        "Aligning Dest",     // 6
        "Lowering Fork",     // 7
    ];

    function missionSubstep(d) {
        // Returns the current substep index (0–7) or -1 if idle
        const step = d.step || "";
        const ap   = (d.approach || {}).state || "IDLE";
        if (step === "GO_TO_SOURCE")  return 0;
        if (step === "PICKUP") {
            if (ap === "LIFTING")                       return 3;
            if (["APPROACHING","CENTERING"].includes(ap)) return 2;
            return 1;   // ALIGNING, SEARCHING → detected, trying to align
        }
        if (step === "GO_TO_DEST")    return 4;
        if (step === "DROP") {
            if (ap === "LIFTING")                       return 7;
            if (["APPROACHING","CENTERING"].includes(ap)) return 6;
            return 5;
        }
        if (step === "DONE")          return 8;   // past last substep
        return -1;
    }

    // Populate ArUco ID dropdowns from camera detections
    function refreshArucoIdDropdowns(detections) {
        const selects = [
            document.getElementById("mSrcId"),
            document.getElementById("mDstId"),
        ];
        if (!detections || detections.length === 0) return;
        const ids = [...new Set(detections.map(d => d.id).filter(id => id != null))].sort((a, b) => a - b);
        selects.forEach(sel => {
            if (!sel) return;
            const current = sel.value;
            // Add missing IDs
            ids.forEach(id => {
                if (!sel.querySelector(`option[value="${id}"]`)) {
                    const opt = document.createElement("option");
                    opt.value = id;
                    opt.textContent = `ID ${id}`;
                    sel.appendChild(opt);
                }
            });
            // Restore selection
            if (current != null) sel.value = current;
        });
    }

    // Speed slider live label
    const mDriveSpeedSlider = document.getElementById("mDriveSpeed");
    const mDriveSpeedLabel  = document.getElementById("mDriveSpeedValue");
    mDriveSpeedSlider?.addEventListener("input", () => {
        if (mDriveSpeedLabel) mDriveSpeedLabel.textContent = mDriveSpeedSlider.value;
    });

    // Helper: format saved coords for display
    function fmtCoords(x, y, yaw) {
        return `X: ${parseFloat(x).toFixed(3)} m  |  Y: ${parseFloat(y).toFixed(3)} m  |  Yaw: ${parseFloat(yaw).toFixed(2)} rad`;
    }

    // "Set from Nav Goal" — save current nav-x/nav-y/nav-yaw into hidden fields and update display
    document.getElementById("mSrcFromMapBtn")?.addEventListener("click", () => {
        const x   = document.getElementById("nav-x")?.value   || "0";
        const y   = document.getElementById("nav-y")?.value   || "0";
        const yaw = document.getElementById("nav-yaw")?.value || "0";
        document.getElementById("mSrcX").value   = x;
        document.getElementById("mSrcY").value   = y;
        document.getElementById("mSrcYaw").value = yaw;
        const disp = document.getElementById("mSrcDisplay");
        if (disp) { disp.textContent = fmtCoords(x, y, yaw); disp.style.color = "#38bdf8"; }
    });
    document.getElementById("mDstFromMapBtn")?.addEventListener("click", () => {
        const x   = document.getElementById("nav-x")?.value   || "0";
        const y   = document.getElementById("nav-y")?.value   || "0";
        const yaw = document.getElementById("nav-yaw")?.value || "0";
        document.getElementById("mDstX").value   = x;
        document.getElementById("mDstY").value   = y;
        document.getElementById("mDstYaw").value = yaw;
        const disp = document.getElementById("mDstDisplay");
        if (disp) { disp.textContent = fmtCoords(x, y, yaw); disp.style.color = "#34d399"; }
    });

    function updateMissionProgress(d) {
        const isRunning = !!d.running;
        const isDone    = d.state === "DONE";
        const cur       = isDone ? 8 : (isRunning ? missionSubstep(d) : -1);

        for (let i = 0; i < 8; i++) {
            const stepEl = document.getElementById(`mstep${i}`);
            const lineEl = document.getElementById(`mline${i}`);
            if (!stepEl) continue;

            const done   = isDone || cur > i;
            const active = !done && isRunning && cur === i;

            stepEl.classList.toggle("done",   done);
            stepEl.classList.toggle("active", active);
            if (lineEl) lineEl.classList.toggle("done", done || (isRunning && cur > i));
        }
    }

    const MISSION_STATE_COLORS = {
        IDLE:     { bg: "#1e293b", fg: "#94a3b8" },
        RUNNING:  { bg: "#1e3a8a", fg: "#93c5fd" },
        DONE:     { bg: "#064e3b", fg: "#6ee7b7" },
        STOPPED:  { bg: "#1e293b", fg: "#94a3b8" },
        FAILED:   { bg: "#7f1d1d", fg: "#fecaca" },
    };

    function updateMissionUI(d) {
        if (d.flip && window.syncNavFlip) window.syncNavFlip(d.flip);
        const state   = (d.state || "IDLE").toUpperCase();
        const running = !!d.running;
        const colors  = MISSION_STATE_COLORS[state] || MISSION_STATE_COLORS.IDLE;

        if (missionStateTag) {
            missionStateTag.textContent = state;
            missionStateTag.style.background = colors.bg;
            missionStateTag.style.color = colors.fg;
        }
        if (missionMsgEl) missionMsgEl.textContent = d.message || "";
        const canResume = !running && (state === "STOPPED" || state === "FAILED");
        if (missionStartBtn)  missionStartBtn.disabled  = running;
        if (missionResumeBtn) missionResumeBtn.disabled = !canResume;
        if (missionStopBtn)   missionStopBtn.disabled   = !running;

        updateMissionProgress(d);

        // Also refresh ArUco dropdowns from approach detections
        const ap = d.approach || {};
        if (ap.marker_id != null) refreshArucoIdDropdowns([{ id: ap.marker_id }]);
    }

    missionStartBtn?.addEventListener("click", async () => {
        const payload = {
            source_x:   parseFloat(document.getElementById("mSrcX")?.value)   || 0,
            source_y:   parseFloat(document.getElementById("mSrcY")?.value)   || 0,
            source_yaw: parseFloat(document.getElementById("mSrcYaw")?.value) || 0,
            source_id:   Number(document.getElementById("mSrcId")?.value   ?? 0),
            dest_x:      parseFloat(document.getElementById("mDstX")?.value)   || 0,
            dest_y:      parseFloat(document.getElementById("mDstY")?.value)   || 0,
            dest_yaw:    parseFloat(document.getElementById("mDstYaw")?.value) || 0,
            dest_id:     Number(document.getElementById("mDstId")?.value   ?? 1),
            stop_cm:      parseFloat(document.getElementById("mStopCm")?.value)      || 11,
            src_early_cm: parseFloat(document.getElementById("mSrcEarlyCm")?.value) || 30,
            dst_early_cm: parseFloat(document.getElementById("mDstEarlyCm")?.value) || 30,
            drive_speed: parseInt(document.getElementById("mDriveSpeed")?.value) || 90,
        };

        const srcSet = document.getElementById("mSrcDisplay")?.style.color === "rgb(56, 189, 248)";
        const dstSet = document.getElementById("mDstDisplay")?.style.color === "rgb(52, 211, 153)";
        if (!srcSet || !dstSet) {
            const missing = [!srcSet && "Source", !dstSet && "Destination"].filter(Boolean).join(" and ");
            alert(`${missing} goal not set.\nUse the Nav Goal panel to set a goal, then click "Set from Nav Goal".`);
            return;
        }

        try {
            const resp = await fetch("/api/mission/start", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify(payload),
            });
            updateMissionUI(await resp.json());
        } catch (e) {
            if (missionMsgEl) missionMsgEl.textContent = `Error: ${e}`;
        }
    });

    missionStopBtn?.addEventListener("click", async () => {
        try {
            const resp = await fetch("/api/mission/stop", { method: "POST" });
            updateMissionUI(await resp.json());
        } catch (_) {}
    });

    missionResumeBtn?.addEventListener("click", async () => {
        try {
            const resp = await fetch("/api/mission/resume", { method: "POST" });
            updateMissionUI(await resp.json());
        } catch (e) {
            if (missionMsgEl) missionMsgEl.textContent = `Resume error: ${e}`;
        }
    });

    // Also refresh dropdowns whenever camera detections update
    setInterval(async () => {
        try {
            const resp = await fetch("/api/camera/status");
            const st = await resp.json();
            if (Array.isArray(st.detections)) refreshArucoIdDropdowns(st.detections);
        } catch (_) {}
    }, 2000);

    // Poll mission status at 5 Hz
    setInterval(async () => {
        try {
            const resp = await fetch("/api/mission/status");
            updateMissionUI(await resp.json());
        } catch (_) {}
    }, 200);

})();

// =============================================================================
// ARUCO REGISTRY & VOICE MISSION
// =============================================================================
(function () {

  // ── Shared state ───────────────────────────────────────────────────────────
  let _map      = null;   // { img, resolution, width, height, origin_x, origin_y }
  let _reg      = {};     // { "2": { x, y, yaw, label, approach: { x, y, yaw } } }
  let _pending  = null;   // { x, y, yaw } — marker being drawn right now
  let _drag     = null;   // { cx, cy, cur } — canvas coords of drag start + live cursor
  let _voiceRec = null;
  let _voiceOn  = false;
  let _parsed   = null;   // last successful /api/voice/parse result

  // ── Map helpers ────────────────────────────────────────────────────────────
  function mapToCanvas(canvas, mx, my) {
    if (!_map) return { x: 0, y: 0 };
    const sx = canvas.width  / (_map.width  * _map.resolution);
    const sy = canvas.height / (_map.height * _map.resolution);
    return {
      x: (mx - _map.origin_x) * sx,
      y: canvas.height - (my - _map.origin_y) * sy,
    };
  }

  function canvasToMap(canvas, cx, cy) {
    if (!_map) return { x: 0, y: 0 };
    return {
      x: cx  / canvas.width  * (_map.width  * _map.resolution) + _map.origin_x,
      y: (1 - cy / canvas.height) * (_map.height * _map.resolution) + _map.origin_y,
    };
  }

  function clientToCanvas(canvas, e) {
    const r = canvas.getBoundingClientRect();
    return {
      x: (e.clientX - r.left) * canvas.width  / r.width,
      y: (e.clientY - r.top)  * canvas.height / r.height,
    };
  }

  function computeApproach(m) {
    const d = 0.80;
    return {
      x:   m.x + d * Math.cos(m.yaw),
      y:   m.y + d * Math.sin(m.yaw),
      yaw: Math.atan2(Math.sin(m.yaw + Math.PI), Math.cos(m.yaw + Math.PI)),
    };
  }

  // ── Map loading ─────────────────────────────────────────────────────────────
  // Uses the offscreen canvas already rendered by the Navigation section.
  // window._navMapState is set there whenever the user loads a saved map.
  function reloadMap() {
    const state = window._navMapState;
    if (!state || !state.offscreen) return;   // no map loaded in nav section yet
    _map = {
      img:        state.offscreen,
      resolution: state.info.resolution,
      width:      state.info.width,
      height:     state.info.height,
      origin_x:   state.info.origin.x,
      origin_y:   state.info.origin.y,
    };
    sizeCanvases();
    const nm = document.getElementById('arucoRegNoMap');
    if (nm) nm.style.display = 'none';
    redrawAll();
  }

  function sizeCanvases() {
    if (!_map) return;
    const aspect = _map.height / _map.width;
    [
      { id: 'arucoRegCanvas',     fallback: 500 },
      { id: 'arucoVisCanvas',     fallback: 300 },
      { id: 'voicePreviewCanvas', fallback: 320 },
    ].forEach(({ id, fallback }) => {
      const c = document.getElementById(id);
      if (!c) return;
      const w = (c.parentElement ? c.parentElement.clientWidth : 0) ||
                c.offsetWidth || fallback;
      c.width  = Math.max(Math.round(w), 80);
      c.height = Math.round(c.width * aspect);
    });
  }

  // ── Registry CRUD ─────────────────────────────────────────────────────────
  async function fetchRegistry() {
    try {
      const r = await fetch('/api/aruco/registry');
      const d = await r.json();
      if (d.success) { _reg = d.markers || {}; renderList(); redrawAll(); updateTag(); }
    } catch {}
  }

  async function saveMarker() {
    if (!_pending) return;
    const id    = document.getElementById('regMarkerId').value.trim();
    const label = document.getElementById('regMarkerLabel').value.trim();
    if (!id) { alert('Enter a marker ID first'); return; }
    const r = await fetch('/api/aruco/registry', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ id, x: _pending.x, y: _pending.y,
                              yaw: _pending.yaw, label: label || `Marker ${id}` }),
    });
    const d = await r.json();
    if (d.success) {
      _reg     = d.markers;
      _pending = null;
      _drag    = null;
      const btn = document.getElementById('saveMarkerBtn');
      if (btn) { btn.disabled = true; btn.style.opacity = '0.4'; }
      renderList(); redrawAll(); updateTag();
    }
  }

  async function deleteMarker(id) {
    if (!confirm(`Delete marker ${id}?`)) return;
    const r = await fetch(`/api/aruco/registry/${id}`, { method: 'DELETE' });
    const d = await r.json();
    if (d.success) { _reg = d.markers; renderList(); redrawAll(); updateTag(); }
  }

  function cancel() {
    _pending = null;
    _drag    = null;
    const btn = document.getElementById('saveMarkerBtn');
    if (btn) { btn.disabled = true; btn.style.opacity = '0.4'; }
    redrawAll();
  }

  function updateTag() {
    const n = Object.keys(_reg).length;
    const t = document.getElementById('arucoRegTag');
    if (t) t.textContent = `${n} marker${n !== 1 ? 's' : ''}`;
  }

  // ── Marker list UI ─────────────────────────────────────────────────────────
  function renderList() {
    renderVoiceSelects();
    const el = document.getElementById('arucoMarkerList');
    if (!el) return;
    const ids = Object.keys(_reg).sort((a, b) => Number(a) - Number(b));
    if (!ids.length) {
      el.innerHTML = '<div style="padding:14px;text-align:center;color:#334155;">No markers yet</div>';
      return;
    }
    el.innerHTML = ids.map(id => {
      const m  = _reg[id];
      const ap = m.approach || {};
      return `
        <div style="padding:8px 10px;border-bottom:1px solid #0f172a;display:flex;gap:8px;align-items:flex-start;">
          <div style="width:28px;height:28px;border-radius:4px;background:#0ea5e9;display:flex;align-items:center;
                      justify-content:center;font-weight:700;font-size:13px;flex-shrink:0;color:#fff;">
            ${id}
          </div>
          <div style="flex:1;min-width:0;">
            <div style="font-size:12px;font-weight:600;color:#e2e8f0;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;">
              ${m.label || `Marker ${id}`}
            </div>
            <div style="font-size:10px;color:#475569;margin-top:1px;">
              pos (${m.x.toFixed(2)}, ${m.y.toFixed(2)}) · yaw ${(m.yaw * 180 / Math.PI).toFixed(0)}°
            </div>
            <div style="font-size:10px;color:#38bdf8;margin-top:1px;">
              nav→ (${(ap.x||0).toFixed(2)}, ${(ap.y||0).toFixed(2)})
            </div>
          </div>
          <button onclick="arucoReg.del('${id}')"
                  style="padding:3px 7px;background:#ef4444;border:none;border-radius:3px;color:#fff;cursor:pointer;font-size:11px;flex-shrink:0;">
            ✕
          </button>
        </div>`;
    }).join('');
  }

  // ── Drawing ────────────────────────────────────────────────────────────────
  function redrawAll() {
    drawRegCanvas();
    drawVisCanvas();
    drawVoiceCanvas(_parsed ? _parsed.source_id : null, _parsed ? _parsed.dest_id : null);
  }

  function drawBase(canvas) {
    const ctx = canvas.getContext('2d');
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (_map) ctx.drawImage(_map.img, 0, 0, canvas.width, canvas.height);
    else { ctx.fillStyle = '#0f172a'; ctx.fillRect(0, 0, canvas.width, canvas.height); }
    return ctx;
  }

  function arrowhead(ctx, fx, fy, tx, ty, size) {
    const a = Math.atan2(ty - fy, tx - fx);
    ctx.beginPath();
    ctx.moveTo(tx, ty);
    ctx.lineTo(tx - size * Math.cos(a - 0.4), ty - size * Math.sin(a - 0.4));
    ctx.lineTo(tx - size * Math.cos(a + 0.4), ty - size * Math.sin(a + 0.4));
    ctx.closePath();
    ctx.fill();
  }

  function drawMarker(ctx, canvas, id, m, highlight) {
    if (!_map) return;
    const pos = mapToCanvas(canvas, m.x, m.y);
    const sz  = 11;
    const col = highlight === 'src' ? '#22c55e' : highlight === 'dst' ? '#f59e0b' : '#38bdf8';
    const dim = highlight === null ? '#94a3b8' : col;

    // Square body
    ctx.fillStyle   = col;
    ctx.strokeStyle = '#fff';
    ctx.lineWidth   = 1.5;
    ctx.beginPath(); ctx.rect(pos.x - sz/2, pos.y - sz/2, sz, sz); ctx.fill(); ctx.stroke();

    // ID label
    ctx.fillStyle    = '#000';
    ctx.font         = `bold ${Math.round(sz * 0.75)}px monospace`;
    ctx.textAlign    = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(id, pos.x, pos.y);

    if (m.yaw !== undefined) {
      // Direction arrow (facing direction)
      const alen = 26;
      const ex = pos.x + alen * Math.cos(m.yaw);
      const ey = pos.y - alen * Math.sin(m.yaw);  // flip Y (canvas Y down)
      ctx.strokeStyle = dim;
      ctx.fillStyle   = dim;
      ctx.lineWidth   = 1.5;
      ctx.beginPath(); ctx.moveTo(pos.x, pos.y); ctx.lineTo(ex, ey); ctx.stroke();
      arrowhead(ctx, pos.x, pos.y, ex, ey, 5);

      // Nav-goal dot
      const ap = m.approach || computeApproach(m);
      const apos = mapToCanvas(canvas, ap.x, ap.y);
      const acolor = highlight === 'src' ? '#16a34a' : highlight === 'dst' ? '#d97706' : '#a78bfa';
      ctx.fillStyle   = acolor;
      ctx.strokeStyle = '#fff';
      ctx.lineWidth   = 1;
      ctx.beginPath(); ctx.arc(apos.x, apos.y, 5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      // small approach arrow (pointing at marker)
      const aax = apos.x + 10 * Math.cos(ap.yaw);
      const aay = apos.y - 10 * Math.sin(ap.yaw);
      ctx.strokeStyle = acolor;
      ctx.fillStyle   = acolor;
      ctx.lineWidth   = 1;
      ctx.beginPath(); ctx.moveTo(apos.x, apos.y); ctx.lineTo(aax, aay); ctx.stroke();
      arrowhead(ctx, apos.x, apos.y, aax, aay, 4);
    }
  }

  function drawRegCanvas() {
    const canvas = document.getElementById('arucoRegCanvas');
    if (!canvas) return;
    const ctx = drawBase(canvas);
    for (const [id, m] of Object.entries(_reg)) drawMarker(ctx, canvas, id, m, null);
    if (_pending) {
      drawMarker(ctx, canvas, '?', { ..._pending, approach: computeApproach(_pending) }, null);
      if (_drag && _drag.cur) {
        ctx.strokeStyle = 'rgba(251,191,36,0.7)';
        ctx.setLineDash([5, 5]);
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(_drag.cx, _drag.cy);
        ctx.lineTo(_drag.cur.cx, _drag.cur.cy);
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }
  }

  function drawVisCanvas() {
    const canvas = document.getElementById('arucoVisCanvas');
    if (!canvas) return;
    const ctx = drawBase(canvas);
    for (const [id, m] of Object.entries(_reg)) drawMarker(ctx, canvas, id, m, null);
  }

  function drawVoiceCanvas(srcId, dstId) {
    const canvas = document.getElementById('voicePreviewCanvas');
    if (!canvas) return;
    const ctx = drawBase(canvas);
    for (const [id, m] of Object.entries(_reg)) {
      const hl = id === String(srcId) ? 'src' : id === String(dstId) ? 'dst' : null;
      drawMarker(ctx, canvas, id, m, hl);
    }
  }

  // ── Registry canvas mouse events ──────────────────────────────────────────
  function setupRegCanvas() {
    const canvas = document.getElementById('arucoRegCanvas');
    if (!canvas) return;

    canvas.addEventListener('mousedown', e => {
      const cv = clientToCanvas(canvas, e);
      const mp = canvasToMap(canvas, cv.x, cv.y);
      _pending = { x: mp.x, y: mp.y, yaw: 0, approach: computeApproach({ x: mp.x, y: mp.y, yaw: 0 }) };
      _drag    = { cx: cv.x, cy: cv.y, cur: null };
      const btn = document.getElementById('saveMarkerBtn');
      if (btn) { btn.disabled = false; btn.style.opacity = '1'; }
      drawRegCanvas();
    });

    canvas.addEventListener('mousemove', e => {
      if (!_drag || !_pending || !(e.buttons & 1)) return;  // only while left button held
      const cv  = clientToCanvas(canvas, e);
      _drag.cur = { cx: cv.x, cy: cv.y };
      const dx  = cv.x - _drag.cx;
      const dy  = -(cv.y - _drag.cy);  // flip Y (canvas Y is downward)
      if (Math.hypot(dx, dy) > 6) {
        _pending.yaw      = Math.atan2(dy, dx);
        _pending.approach = computeApproach(_pending);
      }
      drawRegCanvas();
    });

    canvas.addEventListener('mouseup', () => {
      _drag = null;      // clear drag so line stops following the mouse
      drawRegCanvas();
    });

    canvas.addEventListener('mouseleave', () => {
      _drag = null;
      drawRegCanvas();
    });
  }

  // ── Voice recognition ─────────────────────────────────────────────────────
  function setupVoice() {
    const SpeechRec = window.SpeechRecognition || window.webkitSpeechRecognition;
    const statusEl  = document.getElementById('voiceStatusText');
    const subEl     = document.getElementById('voiceStatusSub');
    if (!SpeechRec) {
      if (statusEl) statusEl.textContent = 'Not available in this browser';
      if (subEl)    subEl.textContent    = 'Use Chrome for voice commands';
      const btn = document.getElementById('voiceMicBtn');
      if (btn) { btn.disabled = true; btn.style.opacity = '0.35'; }
      return;
    }
    _voiceRec = new SpeechRec();
    const langSel = document.getElementById('voiceLang');
    const savedLang = localStorage.getItem('voiceLang') || 'en-IN';
    if (langSel) {
      langSel.value = savedLang;
      langSel.onchange = () => {
        localStorage.setItem('voiceLang', langSel.value);
        _voiceRec.lang = langSel.value;
      };
    }
    _voiceRec.lang           = savedLang;
    _voiceRec.interimResults = true;
    _voiceRec.maxAlternatives = 5;   // backend picks the alternative whose IDs are registered

    _voiceRec.onstart = () => {
      _voiceOn = true;
      const btn = document.getElementById('voiceMicBtn');
      if (btn) { btn.textContent = '⏹'; btn.style.background = '#ef4444'; btn.style.borderColor = '#f87171'; }
      if (statusEl) { statusEl.textContent = '🎙 Listening…'; statusEl.style.color = '#38bdf8'; }
      const t = document.getElementById('voiceStateTag');
      if (t) { t.textContent = 'LISTENING'; t.style.background = '#0369a1'; t.style.color = '#7dd3fc'; }
    };

    _voiceRec.onresult = e => {
      let final = '', interim = '';
      const alts = [];
      for (let i = e.resultIndex; i < e.results.length; i++) {
        const t = e.results[i][0].transcript;
        if (e.results[i].isFinal) {
          final += t;
          for (let k = 1; k < e.results[i].length; k++) alts.push(e.results[i][k].transcript);
        } else interim += t;
      }
      const display = final || interim;
      const el = document.getElementById('voiceTranscript');
      if (el) { el.value = display; el.style.fontStyle = final ? 'normal' : 'italic'; }
      if (final) parseVoice(final.trim(), alts.map(a => a.trim()));
    };

    _voiceRec.onerror = e => {
      const hints = {
        'not-allowed':   'Mic blocked: page must be https/localhost or whitelisted in chrome://flags',
        'no-speech':     'No speech heard, try again closer to the mic',
        'network':       'Speech service unreachable: this browser needs internet access',
        'audio-capture': 'No microphone found',
      };
      if (statusEl) { statusEl.textContent = `Error: ${e.error}`; statusEl.style.color = '#f87171'; }
      if (subEl && hints[e.error]) subEl.textContent = hints[e.error];
    };

    _voiceRec.onend = () => {
      _voiceOn = false;
      const btn = document.getElementById('voiceMicBtn');
      if (btn) { btn.textContent = '🎤'; btn.style.background = '#0ea5e9'; btn.style.borderColor = '#38bdf8'; }
      if (statusEl) { statusEl.textContent = 'Press to speak'; statusEl.style.color = '#94a3b8'; }
      const t = document.getElementById('voiceStateTag');
      if (t) { t.textContent = 'IDLE'; t.style.background = '#1e293b'; t.style.color = '#94a3b8'; }
    };
  }

  function toggleVoice() {
    if (!_voiceRec) return;
    if (_voiceOn) _voiceRec.stop(); else _voiceRec.start();
  }

  // ── Manual source / destination dropdowns ───────────────────────────────
  function renderVoiceSelects() {
    const ids = Object.keys(_reg).sort((a, b) => Number(a) - Number(b));
    for (const selId of ['voiceSrcSel', 'voiceDstSel']) {
      const sel = document.getElementById(selId);
      if (!sel) continue;
      const prev = sel.value;
      sel.innerHTML = '<option value="">— select —</option>' + ids.map(id =>
        `<option value="${id}">#${id} · ${_reg[id].label || `Marker ${id}`}</option>`).join('');
      if (ids.includes(prev)) sel.value = prev;
    }
  }

  function setVoiceSelects(srcId, dstId) {
    const s = document.getElementById('voiceSrcSel');
    const d = document.getElementById('voiceDstSel');
    if (s) s.value = (srcId != null && _reg[srcId] != null) ? String(srcId) : '';
    if (d) d.value = (dstId != null && _reg[dstId] != null) ? String(dstId) : '';
  }

  function selectManual() {
    const s = document.getElementById('voiceSrcSel');
    const d = document.getElementById('voiceDstSel');
    if (!s || !d || !s.value || !d.value) return;
    const text = `from ${s.value} to ${d.value}`;
    const el = document.getElementById('voiceTranscript');
    if (el) { el.value = text; el.style.fontStyle = 'normal'; }
    parseVoice(text, []);
  }

  function parseTyped() {
    const el = document.getElementById('voiceTranscript');
    const text = el ? el.value.trim() : '';
    if (text) parseVoice(text, []);
  }

  async function parseVoice(text, alternatives = []) {
    const resEl  = document.getElementById('voiceParsedResult');
    const startB = document.getElementById('voiceStartMissionBtn');
    if (resEl) resEl.innerHTML = '<span style="color:#475569;">Parsing…</span>';
    try {
      const r = await fetch('/api/voice/parse', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ text, alternatives }),
      });
      const d = await r.json();
      const el = document.getElementById('voiceTranscript');
      if (el && d.text && d.text !== text) el.value = d.text;   // a better alternative was chosen
      setVoiceSelects(d.source_id, d.dest_id);
      if (d.success) {
        _parsed = d;
        if (resEl) resEl.innerHTML = `
          <div style="margin-bottom:5px;line-height:1.6;">
            <span style="color:#22c55e;font-weight:700;">↑ Source</span>
            <span style="color:#e2e8f0;font-weight:700;margin:0 6px;">ArUco #${d.source_id}</span>
            <span style="color:#475569;">→ nav (${d.source_pose.x.toFixed(2)}, ${d.source_pose.y.toFixed(2)})
              yaw ${(d.source_pose.yaw * 180 / Math.PI).toFixed(0)}°</span>
          </div>
          <div style="margin-bottom:5px;line-height:1.6;">
            <span style="color:#f59e0b;font-weight:700;">↓ Dest</span>
            <span style="color:#e2e8f0;font-weight:700;margin:0 6px;">ArUco #${d.dest_id}</span>
            <span style="color:#475569;">→ nav (${d.dest_pose.x.toFixed(2)}, ${d.dest_pose.y.toFixed(2)})
              yaw ${(d.dest_pose.yaw * 180 / Math.PI).toFixed(0)}°</span>
          </div>
          <div style="font-size:11px;color:#475569;margin-bottom:3px;">Understood: “${d.normalised}”</div>
          <div style="font-size:11px;color:#334155;">Trigger: ${d.trigger_cm} cm &nbsp;·&nbsp; Approach: 80 cm</div>`;
        if (startB) { startB.disabled = false; startB.style.opacity = '1'; }
        const t = document.getElementById('voiceStateTag');
        if (t) { t.textContent = 'READY'; t.style.background = '#14532d'; t.style.color = '#86efac'; }
        drawVoiceCanvas(d.source_id, d.dest_id);
      } else {
        _parsed = null;
        if (resEl) resEl.innerHTML = `<span style="color:#ef4444;">❌ ${d.error}</span>`;
        if (startB) { startB.disabled = true; startB.style.opacity = '0.4'; }
        drawVoiceCanvas(null, null);
      }
    } catch (e) {
      if (resEl) resEl.innerHTML = `<span style="color:#ef4444;">❌ ${e.message}</span>`;
    }
  }

  async function startMission() {
    if (!_parsed) return;
    const resEl  = document.getElementById('voiceParsedResult');
    const startB = document.getElementById('voiceStartMissionBtn');
    try {
      const r = await fetch('/api/voice/mission', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ source_id: _parsed.source_id, dest_id: _parsed.dest_id }),
      });
      const d = await r.json();
      if (d.success) {
        if (resEl) resEl.innerHTML += '<div style="margin-top:7px;color:#22c55e;font-weight:700;">✅ Mission started!</div>';
        if (startB) { startB.disabled = true; startB.style.opacity = '0.4'; }
        _parsed = null;
        const t = document.getElementById('voiceStateTag');
        if (t) { t.textContent = 'RUNNING'; t.style.background = '#1e3a5f'; t.style.color = '#7dd3fc'; }
      } else {
        if (resEl) resEl.innerHTML += `<div style="margin-top:7px;color:#ef4444;">❌ ${d.error}</div>`;
      }
    } catch (e) { console.error('voice mission:', e); }
  }

  function clearVoice() {
    _parsed = null;
    const t  = document.getElementById('voiceTranscript');
    const p  = document.getElementById('voiceParsedResult');
    const b  = document.getElementById('voiceStartMissionBtn');
    const tg = document.getElementById('voiceStateTag');
    if (t)  { t.value = ''; t.style.fontStyle = 'italic'; }
    setVoiceSelects(null, null);
    if (p)  p.innerHTML = 'Waiting for voice command…';
    if (b)  { b.disabled = true; b.style.opacity = '0.4'; }
    if (tg) { tg.textContent = 'IDLE'; tg.style.background = '#1e293b'; tg.style.color = '#94a3b8'; }
    drawVoiceCanvas(null, null);
  }

  // ── Init ──────────────────────────────────────────────────────────────────
  function init() {
    setupRegCanvas();
    setupVoice();
    // Try to use whatever map is already loaded; also hook for future loads.
    reloadMap();
    window._onNavMapLoaded = reloadMap;
    fetchRegistry();
  }

  // Expose to window (for inline onclick handlers in HTML)
  window.arucoReg = {
    save:      saveMarker,
    del:       deleteMarker,
    cancel:    cancel,
    reloadMap: reloadMap,   // "↺ Map" button — re-reads _navMapState
  };
  window.voiceMission = {
    toggle: toggleVoice,
    start:  startMission,
    clear:  clearVoice,
    parse:  parseTyped,
    select: selectManual,
  };

  if (document.readyState === 'loading')
    document.addEventListener('DOMContentLoaded', init);
  else
    init();

})();


// =============================================================================
// NAV HEADING FLIP TOGGLES (Mission Control + Voice Mission share one state)
// =============================================================================
(function () {
  let _pendingUntil = 0;   // ignore status polls briefly after a local click

  function setAll(flip) {
    document.querySelectorAll('input.nav-flip').forEach(cb => {
      const v = !!flip[cb.dataset.leg];
      if (cb.checked !== v) cb.checked = v;
    });
  }

  window.syncNavFlip = flip => { if (Date.now() > _pendingUntil) setAll(flip); };

  document.addEventListener('change', async e => {
    const cb = e.target;
    if (!cb.classList || !cb.classList.contains('nav-flip')) return;
    const leg = cb.dataset.leg;
    _pendingUntil = Date.now() + 1500;
    document.querySelectorAll(`input.nav-flip[data-leg="${leg}"]`).forEach(o => { o.checked = cb.checked; });
    try {
      const r = await fetch('/api/mission/flip', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ [leg]: cb.checked }),
      });
      const d = await r.json();
      if (d.flip) setAll(d.flip);
    } catch (err) {
      console.error('nav flip:', err);
    }
  });
})();


// =============================================================================
// CALIBRATION & ALIGNMENT DEBUG
// =============================================================================
(function () {
  'use strict';

  const _cal = {
    lastDir:    null,
    lastNavDir: null,
    poseTimer:  null,
    tests: {
      forward: null, backward: null, left: null, right: null,
      nav_forward: null, nav_backward: null,
    },
  };

  // ── Tab switching ────────────────────────────────────────────────────────────
  document.querySelectorAll('.cal-tab-btn').forEach(btn => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.cal-tab-btn').forEach(b => b.classList.remove('active'));
      document.querySelectorAll('.cal-pane').forEach(p => { p.style.display = 'none'; });
      btn.classList.add('active');
      const pane = document.getElementById('calPane-' + btn.dataset.pane);
      if (pane) pane.style.display = '';
    });
  });

  // ── D-Pad: physical movement test ────────────────────────────────────────────
  async function testMove(direction) {
    const dur = parseFloat(document.getElementById('calDur').value) || 1.0;
    const spd = parseInt(document.getElementById('calSpd').value)   || 60;
    const statusEl = document.getElementById('calMoveStatus');

    _cal.lastDir = direction;
    statusEl.textContent = `Sending ${direction} command...`;
    statusEl.style.color  = '#fde68a';
    document.getElementById('calConfirmRow').style.display = 'none';

    try {
      const r = await fetch('/api/calibration/test/move', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ direction, duration: dur, speed: spd }),
      });
      const d = await r.json();
      if (d.success) {
        const prompts = {
          forward:  'Did the FORK lead? (fork = robot front)',
          backward: 'Did the BACK lead? (fork trailing)',
          left:     'Did the robot turn LEFT (counter-clockwise)?',
          right:    'Did the robot turn RIGHT (clockwise)?',
        };
        statusEl.textContent = `Moving ${direction} for ${dur}s — observe physical robot.`;
        statusEl.style.color  = '#38bdf8';
        document.getElementById('calConfirmPrompt').textContent = prompts[direction] || 'Did it move as expected?';
        setTimeout(() => {
          document.getElementById('calConfirmRow').style.display = '';
        }, dur * 1000 + 400);
      } else {
        statusEl.textContent = `ESP32 error: ${d.error || 'failed'}`;
        statusEl.style.color  = '#ef4444';
      }
    } catch (err) {
      statusEl.textContent = `Network error: ${err.message}`;
      statusEl.style.color  = '#ef4444';
    }
  }

  document.getElementById('calFwd').addEventListener('click',   () => testMove('forward'));
  document.getElementById('calBack').addEventListener('click',  () => testMove('backward'));
  document.getElementById('calLeft').addEventListener('click',  () => testMove('left'));
  document.getElementById('calRight').addEventListener('click', () => testMove('right'));
  document.getElementById('calStop').addEventListener('click', async () => {
    await fetch('/api/calibration/test/move', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ direction: 'forward', duration: 0.1, speed: 0 }),
    }).catch(() => {});
    const statusEl = document.getElementById('calMoveStatus');
    statusEl.textContent = 'Stopped.';
    statusEl.style.color  = '#94a3b8';
    document.getElementById('calConfirmRow').style.display = 'none';
  });

  // ── Confirm result buttons ───────────────────────────────────────────────────
  function setTestResult(key, ok) {
    _cal.tests[key] = ok;
    const tile  = document.getElementById('calTile-' + key);
    const state = document.getElementById('calState-' + key);
    if (tile)  { tile.style.borderColor = ok ? '#10b981' : '#ef4444'; }
    if (state) {
      state.textContent = ok ? '✓ OK' : '✗ WRONG';
      state.style.color = ok ? '#6ee7b7' : '#fca5a5';
    }
    _updateSummaryBadge();
    _updateSummaryTable();
    fetch('/api/calibration', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ tests: { [key]: ok } }),
    }).catch(() => {});
  }

  document.getElementById('calConfirmOk').addEventListener('click', () => {
    if (!_cal.lastDir) return;
    setTestResult(_cal.lastDir, true);
    const st = document.getElementById('calMoveStatus');
    st.textContent = `✓ ${_cal.lastDir} confirmed correct`;
    st.style.color  = '#6ee7b7';
    document.getElementById('calConfirmRow').style.display = 'none';
  });

  document.getElementById('calConfirmFail').addEventListener('click', () => {
    if (!_cal.lastDir) return;
    setTestResult(_cal.lastDir, false);
    const st = document.getElementById('calMoveStatus');
    st.textContent = `✗ ${_cal.lastDir} wrong — check Settings tab`;
    st.style.color  = '#fca5a5';
    document.getElementById('calConfirmRow').style.display = 'none';
  });

  // ── Compass canvas ───────────────────────────────────────────────────────────
  function drawCompass(yawRad) {
    const canvas = document.getElementById('calCompass');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    const W = canvas.width, H = canvas.height;
    const cx = W / 2, cy = H / 2;
    const r  = Math.min(cx, cy) - 6;

    ctx.clearRect(0, 0, W, H);

    // Outer ring
    ctx.strokeStyle = '#334155'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(cx, cy, r, 0, 2 * Math.PI); ctx.stroke();

    // 8 tick marks
    for (let i = 0; i < 8; i++) {
      const a = (i / 8) * 2 * Math.PI;
      ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(cx + (r - 7) * Math.cos(a), cy + (r - 7) * Math.sin(a));
      ctx.lineTo(cx +  r      * Math.cos(a), cy +  r      * Math.sin(a));
      ctx.stroke();
    }

    // Cardinal labels — screen: right=East, up=North
    // Map ROS yaw to screen: yaw=0 (East) → screenAngle=0 (right) ✓
    //                        yaw=π/2 (North) → screenAngle=-π/2 (up) → screen_a = -yaw
    const cards = [
      { l: 'N', a: -Math.PI / 2, c: '#f59e0b' },
      { l: 'E', a:  0,           c: '#64748b' },
      { l: 'S', a:  Math.PI / 2, c: '#64748b' },
      { l: 'W', a:  Math.PI,     c: '#64748b' },
    ];
    ctx.font = 'bold 11px sans-serif';
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    const lr = r - 14;
    cards.forEach(c => {
      ctx.fillStyle = c.c;
      ctx.fillText(c.l, cx + lr * Math.cos(c.a), cy + lr * Math.sin(c.a));
    });

    // Arrow — convert ROS yaw to screen angle: screenAngle = -yawRad
    const sa  = -yawRad;
    const aLen = r * 0.58;
    const ax  = cx + aLen * Math.cos(sa);
    const ay  = cy + aLen * Math.sin(sa);

    // Arrow shaft
    ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(cx - 6 * Math.cos(sa), cy - 6 * Math.sin(sa));
    ctx.lineTo(ax, ay);
    ctx.stroke();

    // Arrowhead
    const hLen = 10, hAng = Math.PI / 6;
    ctx.fillStyle = '#38bdf8';
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(ax - hLen * Math.cos(sa - hAng), ay - hLen * Math.sin(sa - hAng));
    ctx.lineTo(ax - hLen * Math.cos(sa + hAng), ay - hLen * Math.sin(sa + hAng));
    ctx.closePath(); ctx.fill();

    // "FORK" label near arrowhead
    ctx.font = '9px sans-serif'; ctx.fillStyle = '#f59e0b';
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    const fl = aLen + 13;
    ctx.fillText('FORK', cx + fl * Math.cos(sa), cy + fl * Math.sin(sa));

    // Centre dot
    ctx.fillStyle = '#475569';
    ctx.beginPath(); ctx.arc(cx, cy, 3, 0, 2 * Math.PI); ctx.fill();
  }

  // ── Pose refresh ─────────────────────────────────────────────────────────────
  async function refreshPose() {
    try {
      const r = await fetch('/api/calibration/pose');
      const d = await r.json();
      if (d.success) {
        document.getElementById('calPoseX').textContent       = d.x.toFixed(3) + ' m';
        document.getElementById('calPoseY').textContent       = d.y.toFixed(3) + ' m';
        document.getElementById('calPoseYaw').textContent     = d.yaw.toFixed(4) + ' rad';
        document.getElementById('calPoseYawDeg').textContent  = d.yaw_deg + '°';
        document.getElementById('calPoseCompass').textContent = d.compass;
        // Show fork direction: AMCL yaw points toward physical back, fork is 180° opposite
        const forkYawDeg = ((d.yaw_deg + 180) % 360 + 360) % 360;
        document.getElementById('calCompassDeg').textContent  = forkYawDeg.toFixed(1) + '°';
        drawCompass(d.yaw + Math.PI);
        const sync = document.getElementById('calHeadingSyncStatus');
        sync.textContent = `Heading: ${d.yaw_deg}° (${d.compass}).  If this matches your fork direction → heading sync OK ✓`;
        sync.style.color = '#6ee7b7';
      } else {
        document.getElementById('calPoseCompass').textContent = 'Error: ' + d.error;
        document.getElementById('calPoseCompass').style.color = '#ef4444';
        document.getElementById('calHeadingSyncStatus').textContent = '';
      }
    } catch (err) {
      document.getElementById('calPoseCompass').textContent = 'Network error';
    }
  }

  document.getElementById('calPoseRefresh').addEventListener('click', refreshPose);
  document.getElementById('calPoseAutoRefresh').addEventListener('change', e => {
    clearInterval(_cal.poseTimer);
    if (e.target.checked) _cal.poseTimer = setInterval(refreshPose, 2000);
  });

  // ── Nav2 alignment test ───────────────────────────────────────────────────────
  async function testNav2(direction) {
    const dist     = parseFloat(document.getElementById('calNavDist').value) || 0.4;
    const statusEl = document.getElementById('calNavStatus');
    _cal.lastNavDir = direction;

    statusEl.textContent = `Sending Nav2 ${direction} goal (${dist} m)...`;
    statusEl.style.color  = '#fde68a';

    try {
      const r = await fetch('/api/calibration/test/nav', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ direction, dist }),
      });
      const d = await r.json();
      if (d.success) {
        const g = d.goal;
        statusEl.textContent = `Nav2 goal sent → (${g.x}, ${g.y}, ${g.yaw_deg}°).  Observe: fork should lead.`;
        statusEl.style.color  = '#38bdf8';
      } else {
        statusEl.textContent = `Error: ${d.error}`;
        statusEl.style.color  = '#ef4444';
      }
    } catch (err) {
      statusEl.textContent = `Network error: ${err.message}`;
      statusEl.style.color  = '#ef4444';
    }
  }

  document.getElementById('calNav2Fwd').addEventListener('click',  () => testNav2('forward'));
  document.getElementById('calNav2Back').addEventListener('click', () => testNav2('backward'));
  document.getElementById('calNav2Stop').addEventListener('click', async () => {
    await fetch('/api/calibration/test/nav/stop', { method: 'POST' }).catch(() => {});
    const st = document.getElementById('calNavStatus');
    st.textContent = 'Stopped.'; st.style.color = '#94a3b8';
  });

  document.getElementById('calNavOk').addEventListener('click', () => {
    if (_cal.lastNavDir) setTestResult('nav_' + _cal.lastNavDir, true);
  });
  document.getElementById('calNavFail').addEventListener('click', () => {
    if (_cal.lastNavDir) setTestResult('nav_' + _cal.lastNavDir, false);
  });

  // ── Settings: load / save ─────────────────────────────────────────────────────
  async function loadCalibration() {
    try {
      const r = await fetch('/api/calibration');
      const d = await r.json();
      if (!d.success) return;
      document.getElementById('calVxFlip').checked = !!d.nav_vx_flip;
      document.getElementById('calWzFlip').checked = !!d.nav_wz_flip;
      if (d.notes) document.getElementById('calNotes').value = d.notes;
      if (d.tests) {
        for (const [k, v] of Object.entries(d.tests)) {
          if (v === null || v === undefined) continue;
          _cal.tests[k] = v;
          const tile  = document.getElementById('calTile-' + k);
          const state = document.getElementById('calState-' + k);
          if (tile)  tile.style.borderColor   = v ? '#10b981' : '#ef4444';
          if (state) {
            state.textContent = v ? '✓ OK' : '✗ WRONG';
            state.style.color = v ? '#6ee7b7' : '#fca5a5';
          }
        }
        _updateSummaryBadge();
        _updateSummaryTable();
      }
    } catch (_) {}
  }

  document.getElementById('calSaveBtn').addEventListener('click', async () => {
    const statusEl = document.getElementById('calSaveStatus');
    const payload  = {
      nav_vx_flip: document.getElementById('calVxFlip').checked,
      nav_wz_flip: document.getElementById('calWzFlip').checked,
      notes:       document.getElementById('calNotes').value,
    };
    try {
      const r = await fetch('/api/calibration', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      const d = await r.json();
      statusEl.style.color = d.success ? '#6ee7b7' : '#ef4444';
      statusEl.textContent = d.success
        ? '✓ Saved. Nav2 bridge applies on next sync (~4 s).'
        : `Error: ${d.error}`;
      if (d.success) setTimeout(() => { statusEl.textContent = ''; }, 5000);
    } catch (err) {
      statusEl.textContent = `Error: ${err.message}`;
      statusEl.style.color  = '#ef4444';
    }
  });

  document.getElementById('calResetBtn').addEventListener('click', () => {
    document.getElementById('calVxFlip').checked = true;
    document.getElementById('calWzFlip').checked = true;
    const st = document.getElementById('calSaveStatus');
    st.textContent = 'Defaults restored in UI — click Save & Apply to write.';
    st.style.color  = '#fde68a';
  });

  // ── Summary badge & table ─────────────────────────────────────────────────────
  function _updateSummaryBadge() {
    const badge = document.getElementById('calSummaryBadge');
    const vals  = Object.values(_cal.tests).filter(v => v !== null);
    if (vals.length === 0) {
      badge.textContent = 'NOT TESTED';
      badge.style.background = '#1e293b'; badge.style.color = '#94a3b8';
    } else if (vals.some(v => v === false)) {
      const n = vals.filter(v => !v).length;
      badge.textContent = `${n} FAIL${n > 1 ? 'S' : ''}`;
      badge.style.background = '#7f1d1d'; badge.style.color = '#fca5a5';
    } else if (vals.every(v => v === true)) {
      badge.textContent = `ALL PASS (${vals.length})`;
      badge.style.background = '#065f46'; badge.style.color = '#6ee7b7';
    } else {
      badge.textContent = `${vals.length} TESTED`;
      badge.style.background = '#1e3a8a'; badge.style.color = '#93c5fd';
    }
  }

  function _updateSummaryTable() {
    const el = document.getElementById('calSummaryTable');
    if (!el) return;
    const labels = {
      forward: '↑ Forward', backward: '↓ Backward',
      left: '← Turn Left', right: '→ Turn Right',
      nav_forward: 'Nav2 Forward', nav_backward: 'Nav2 Backward',
    };
    el.innerHTML = Object.entries(_cal.tests).map(([k, v]) => {
      const icon  = v === null ? '?' : v ? '✓' : '✗';
      const color = v === null ? '#475569' : v ? '#6ee7b7' : '#fca5a5';
      return `<div style="display:flex;justify-content:space-between;padding:5px 0;border-bottom:1px solid #1e293b;font-size:12px;">
        <span style="color:#94a3b8;">${labels[k] || k}</span>
        <span style="font-weight:700;color:${color};">${icon}</span>
      </div>`;
    }).join('');
  }

  // ── Init ─────────────────────────────────────────────────────────────────────
  function init() {
    loadCalibration();
    _updateSummaryTable();
    drawCompass(0);  // default: pointing East
  }

  if (document.readyState === 'loading')
    document.addEventListener('DOMContentLoaded', init);
  else
    init();
})();
