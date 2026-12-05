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
    const speedEl = document.getElementById("speed");
    const speedValue = document.getElementById("speedValue");
    let speed = Number(speedEl ? speedEl.value : 120);
    let driveAction = null;
    let liftAction = null;
    let lastMotorSend = 0;

    if (speedEl && speedValue) {
        speedEl.addEventListener("input", () => {
            speed = Number(speedEl.value);
            speedValue.textContent = speed;
            if (driveAction) sendMotor(driveAction);
            if (liftAction) sendMotor(liftAction);
        });
    }

    function sendMotor(action) {
        lastMotorSend = Date.now();
        const url = `/api/motor?a=${encodeURIComponent(action)}&s=${speed}`;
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
    let selectedGoal = null;
    let selectedInitialPose = null;
    let mapClickMode = "goal"; // "goal" or "initialpose"
    let mapRenderMetrics = null;
    let cachedOffscreenMap = null;
    let currentRobotPose = null;
    let robotTrail = [];
    let currentNavPath = [];

    const modeGoalBtn = document.getElementById("modeGoalBtn");
    const modeInitialPoseBtn = document.getElementById("modeInitialPoseBtn");

    modeGoalBtn?.addEventListener("click", () => {
        mapClickMode = "goal";
        modeGoalBtn.style.background = "#2563eb";
        modeGoalBtn.style.color = "white";
        if (modeInitialPoseBtn) {
            modeInitialPoseBtn.style.background = "#1e293b";
            modeInitialPoseBtn.style.color = "#94a3b8";
        }
    });

    modeInitialPoseBtn?.addEventListener("click", () => {
        mapClickMode = "initialpose";
        modeInitialPoseBtn.style.background = "#059669";
        modeInitialPoseBtn.style.color = "white";
        if (modeGoalBtn) {
            modeGoalBtn.style.background = "#1e293b";
            modeGoalBtn.style.color = "#94a3b8";
        }
    });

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

                ctx.fillStyle = "#fb7185";
                ctx.beginPath();
                ctx.arc(gx, gy, 8, 0, Math.PI * 2);
                ctx.fill();
                ctx.strokeStyle = "#ffffff";
                ctx.lineWidth = 2;
                ctx.stroke();

                ctx.fillStyle = "#ffffff";
                ctx.font = "bold 11px sans-serif";
                ctx.fillText("GOAL", gx + 12, gy + 4);
            }

            // 3b. Draw Selected Initial Pose marker if set
            if (selectedInitialPose) {
                const initGridX = (selectedInitialPose.x - info.origin.position.x) / info.resolution;
                const initGridY = (selectedInitialPose.y - info.origin.position.y) / info.resolution;
                const ix = drawX + initGridX * scale;
                const iy = drawY + (height - 1 - initGridY) * scale;

                ctx.fillStyle = "#10b981";
                ctx.beginPath();
                ctx.arc(ix, iy, 7, 0, Math.PI * 2);
                ctx.fill();
                ctx.strokeStyle = "#ffffff";
                ctx.lineWidth = 2;
                ctx.stroke();

                ctx.fillStyle = "#a7f3d0";
                ctx.font = "bold 11px sans-serif";
                ctx.fillText("ESTIMATE", ix + 10, iy + 4);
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
                ctx.rotate(-yaw + Math.PI); // Aligns the visual forks with the actual forward driving direction

                // Robot body (green chassis)
                ctx.fillStyle = "#10b981";
                ctx.strokeStyle = "#ffffff";
                ctx.lineWidth = 2;
                ctx.fillRect(-12, -8, 24, 16);
                ctx.strokeRect(-12, -8, 24, 16);

                // Front forks (orange tines pointing in +X heading direction)
                ctx.fillStyle = "#f59e0b";
                ctx.fillRect(12, -7, 9, 3);
                ctx.fillRect(12, 4, 9, 3);

                // Heading orientation line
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

            // Header titles
            ctx.fillStyle = "#e2e8f0";
            ctx.font = "14px sans-serif";
            ctx.fillText(`OCCUPANCY MAP | ${width} × ${height} (${info.resolution}m/cell)`, 20, 25);
            ctx.font = "12px sans-serif";
            ctx.fillStyle = "#94a3b8";
            ctx.fillText(
                mapClickMode === "initialpose"
                    ? "📍 Mode: Tap anywhere to set ROBOT INITIAL POSE (AMCL Relocalize)"
                    : "🎯 Mode: Tap anywhere on the map to set AUTONOMOUS GOAL",
                20, 45
            );
        }

        function refreshDisplay() {
            if (latestMap) drawOccupancyMap();
            else drawScan();
        }

        // Tap/click on map to choose autonomous destination or initial pose
        canvas.addEventListener("click", event => {
            if (!mapRenderMetrics || !latestMap) return;

            const rect = canvas.getBoundingClientRect();
            const clickX = (event.clientX - rect.left) * (canvas.width / rect.width);
            const clickY = (event.clientY - rect.top) * (canvas.height / rect.height);

            const m = mapRenderMetrics;
            if (clickX < m.drawX || clickX > m.drawX + m.drawWidth ||
                clickY < m.drawY || clickY > m.drawY + m.drawHeight) {
                return;
            }

            const pixelX = (clickX - m.drawX) / m.scale;
            const pixelY = (clickY - m.drawY) / m.scale;

            const gridX = pixelX;
            const gridY = m.height - 1 - pixelY;

            const worldX = m.info.origin.position.x + gridX * m.info.resolution;
            const worldY = m.info.origin.position.y + gridY * m.info.resolution;

            if (mapClickMode === "initialpose") {
                selectedInitialPose = { x: worldX, y: worldY };
                const initX = document.getElementById("init-x");
                const initY = document.getElementById("init-y");
                const initYaw = document.getElementById("init-yaw");
                if (initX) initX.value = worldX.toFixed(2);
                if (initY) initY.value = worldY.toFixed(2);
                const yaw = parseFloat(initYaw?.value) || 0.0;
                publishInitialPose(worldX, worldY, yaw);
            } else {
                selectedGoal = { x: worldX, y: worldY };

                // Update input fields
                const navX = document.getElementById("nav-x");
                const navY = document.getElementById("nav-y");
                if (navX) navX.value = worldX.toFixed(2);
                if (navY) navY.value = worldY.toFixed(2);

                if (navGoalStatus) {
                    navGoalStatus.textContent = `TARGET: (${worldX.toFixed(1)}, ${worldY.toFixed(1)})`;
                    navGoalStatus.style.color = "#38bdf8";
                }
            }

            drawOccupancyMap();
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

        mapTopic.subscribe(message => {
            latestMap = message;
            cachedOffscreenMap = buildOccupancyCache(message);
            refreshDisplay();
            if (mapStatus) {
                mapStatus.textContent = "SLAM MAP LIVE";
                mapStatus.style.color = "#34d399";
            }
        });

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

    function startCameraStream(sensor = currentCamSensor) {
        if (!cameraFeed) return;
        currentCamSensor = sensor;
        updateCamButtons();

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
        camArucoBtn?.addEventListener("click", toggleAruco);
        arucoCalibrateBtn?.addEventListener("click", calibrateArucoDistance);

        setInterval(async () => {
            try {
                const resp = await fetch("/api/camera/status");
                const st = await resp.json();
                if (st.streaming && cameraStatusTag) {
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
    // 4b. ArUco Pallet Alignment (autonomous approach via /api/align/*)
    // ---------------------------------------------------------------------------
    const alignStateTag = document.getElementById("alignStateTag");
    const alignStartBtn = document.getElementById("alignStartBtn");
    const alignStopBtn = document.getElementById("alignStopBtn");
    const alignMessage = document.getElementById("alignMessage");
    const alignForward = document.getElementById("alignForward");
    const alignBearing = document.getElementById("alignBearing");
    const alignWheels = document.getElementById("alignWheels");

    const ALIGN_STATE_COLORS = {
        IDLE: ["#1e293b", "#94a3b8"],
        STARTING: ["#1e3a8a", "#93c5fd"],
        ROTATING: ["#1e3a8a", "#93c5fd"],
        APPROACHING: ["#1e3a8a", "#93c5fd"],
        BACKING: ["#78350f", "#fcd34d"],
        SEARCHING: ["#78350f", "#fcd34d"],
        DONE: ["#064e3b", "#6ee7b7"],
        FAILED: ["#7f1d1d", "#fecaca"],
        STOPPED: ["#7f1d1d", "#fecaca"],
    };

    function renderAlignStatus(st) {
        const state = st.state || "IDLE";
        if (alignStateTag) {
            alignStateTag.textContent = st.running && st.dry_run ? `${state} (DRY RUN)` : state;
            const [bg, fg] = ALIGN_STATE_COLORS[state] || ALIGN_STATE_COLORS.IDLE;
            alignStateTag.style.background = bg;
            alignStateTag.style.color = fg;
        }
        if (alignMessage) alignMessage.textContent = st.message || "";
        const t = st.target;
        if (alignForward) alignForward.textContent = t && typeof t.forward_cm === "number" ? `${t.forward_cm.toFixed(1)} cm` : "-- cm";
        if (alignBearing) alignBearing.textContent = t && typeof t.bearing_deg === "number" ? `${t.bearing_deg > 0 ? "+" : ""}${t.bearing_deg.toFixed(1)}°` : "--°";
        if (alignWheels) alignWheels.textContent = `${st.left ?? 0} / ${st.right ?? 0}`;
        if (alignStartBtn) alignStartBtn.disabled = !!st.running;
    }

    async function pollAlignStatus() {
        try {
            const resp = await fetch("/api/align/status", { cache: "no-store" });
            renderAlignStatus(await resp.json());
        } catch (_) {}
    }

    function readAlignNumber(id) {
        const el = document.getElementById(id);
        if (!el || el.value.trim() === "") return null;
        const v = Number(el.value);
        return Number.isFinite(v) ? v : null;
    }

    alignStartBtn?.addEventListener("click", async () => {
        const body = {
            target_cm: readAlignNumber("alignTargetCm") ?? 20,
            marker_id: readAlignNumber("alignMarkerId"),
            max_speed: readAlignNumber("alignMaxSpeed") ?? 110,
            min_speed: readAlignNumber("alignMinSpeed") ?? 70,
            dry_run: !!document.getElementById("alignDryRun")?.checked,
        };
        try {
            const resp = await fetch("/api/align/start", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify(body),
            });
            const data = await resp.json();
            if (!data.success && alignMessage) {
                alignMessage.textContent = `✗ ${data.error}`;
                return;
            }
            renderAlignStatus(data);
        } catch (err) {
            if (alignMessage) alignMessage.textContent = `✗ ${err}`;
        }
    });

    alignStopBtn?.addEventListener("click", async () => {
        try {
            const resp = await fetch("/api/align/stop", { method: "POST" });
            renderAlignStatus(await resp.json());
        } catch (_) {}
    });

    if (alignStateTag) {
        setInterval(pollAlignStatus, 300);
        pollAlignStatus();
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

    document.getElementById("startMapping")?.addEventListener("click", async () => {
        const res = await apiPost("/api/mapping/start");
        if (res) alert("Mapping started: LiDAR, TF, Odometry, and SLAM Toolbox active.");
    });

    document.getElementById("stopMapping")?.addEventListener("click", async () => {
        const res = await apiPost("/api/mapping/stop");
        if (res) alert("Mapping processes stopped.");
    });

    document.getElementById("saveMap")?.addEventListener("click", async () => {
        const res = await apiPost("/api/map/save");
        if (res) alert("Map saved to:\n" + res.files.join("\n"));
    });

    document.getElementById("startNav2")?.addEventListener("click", async () => {
        const res = await apiPost("/api/nav2/start");
        if (res) alert("Autonomous Nav2 stack & ESP32 velocity bridge started.");
    });

    document.getElementById("stopNav2")?.addEventListener("click", async () => {
        const res = await apiPost("/api/nav2/stop");
        if (res) alert("Nav2 stack stopped.");
    });

    document.getElementById("resetSystemBtn")?.addEventListener("click", async () => {
        if (!confirm("Stop all ROS nodes, kill duplicate processes, and clear DDS shared memory?")) return;
        const res = await apiPost("/api/cleanup");
        if (res) alert("System reset complete: all stale nodes killed and Fast DDS SHM cleared.");
    });

    // Initial pose (2D Pose Estimate) dispatch
    async function publishInitialPose(x, y, yaw) {
        const initialPoseStatus = document.getElementById("initialPoseStatus");
        if (initialPoseStatus) {
            initialPoseStatus.textContent = `SETTING (${x.toFixed(2)}, ${y.toFixed(2)})...`;
            initialPoseStatus.style.background = "#854d0e";
        }

        // 1. Publish directly via ROSLIB if connected
        try {
            const qz = Math.sin(yaw / 2.0);
            const qw = Math.cos(yaw / 2.0);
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
            const res = await apiPost("/api/initialpose", { x, y, yaw });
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
    const autoRefreshCheckbox = document.getElementById("autoRefreshLogs");
    const logTabs = document.querySelectorAll(".log-tab");
    const logContent = document.getElementById("logContent");
    const logHeaderTitle = document.getElementById("logHeaderTitle");
    const logLinesCount = document.getElementById("logLinesCount");

    let activeLogName = "slam";
    let logPollTimer = null;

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
            const res = await fetch(`/api/logs?name=${encodeURIComponent(activeLogName)}&lines=120`);
            const data = await res.json();
            if (logHeaderTitle) {
                logHeaderTitle.textContent = `${activeLogName}.log — Real-time output`;
            }
            if (data.success) {
                logContent.textContent = data.content || "(Log is currently empty)";
                if (logLinesCount) logLinesCount.textContent = `${data.lines} lines`;
            } else {
                logContent.textContent = data.content || data.error || "No log entries found.";
                if (logLinesCount) logLinesCount.textContent = "0 lines";
            }
            // Auto scroll to bottom
            logContent.scrollTop = logContent.scrollHeight;
        } catch (err) {
            logContent.textContent = `Error loading ${activeLogName}.log: ${err.message}`;
        }
    }

    function startLogPolling() {
        stopLogPolling();
        logPollTimer = setInterval(() => {
            if (logsSection && logsSection.style.display !== "none" && autoRefreshCheckbox && autoRefreshCheckbox.checked) {
                fetchCurrentLog();
            }
        }, 2000);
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

    logTabs.forEach(tab => {
        tab.addEventListener("click", () => {
            logTabs.forEach(t => t.classList.remove("active"));
            tab.classList.add("active");
            activeLogName = tab.dataset.log;
            fetchCurrentLog();
        });
    });

    console.log("Unified Forklift Robot Control Center script initialized.");
})();
