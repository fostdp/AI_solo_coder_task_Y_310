(function () {

    const TYPE_NAMES = {
        transport: '运输型',
        navigation: '导航型',
        metering: '计量型',
        irrigation: '灌溉型',
        processing: '加工型',
        military: '军事型'
    };

    const COMPARE_COLORS = ['#c9a96e', '#64c864', '#ff6b6b', '#64b4ff', '#c964ff'];

    function FourBarMechanism(r, c, b, d) {
        this.crank = r;
        this.coupler = c;
        this.rocker = b;
        this.frame = d;
        this.legExtension = b * 1.5;
    }

    FourBarMechanism.prototype.solve = function (theta2) {
        var O2x = 0, O2y = 0;
        var O4x = this.frame, O4y = 0;
        var Ax = O2x + this.crank * Math.cos(theta2);
        var Ay = O2y + this.crank * Math.sin(theta2);

        var dxAB = Ax - O4x;
        var dyAB = Ay - O4y;
        var distAB = Math.sqrt(dxAB * dxAB + dyAB * dyAB);

        if (distAB > this.coupler + this.rocker ||
            distAB < Math.abs(this.coupler - this.rocker) ||
            distAB < 1e-6) {
            return null;
        }

        var cosGamma = (distAB * distAB + this.rocker * this.rocker - this.coupler * this.coupler) /
            (2 * distAB * this.rocker);
        cosGamma = Math.max(-1, Math.min(1, cosGamma));
        var gamma = Math.acos(cosGamma);
        var baseAngle = Math.atan2(dyAB, dxAB);

        var theta4 = baseAngle - gamma;
        var Bx = O4x + this.rocker * Math.cos(theta4);
        var By = O4y + this.rocker * Math.sin(theta4);
        var theta3 = Math.atan2(By - Ay, Bx - Ax);

        return {
            O2: { x: O2x, y: O2y },
            O4: { x: O4x, y: O4y },
            A: { x: Ax, y: Ay },
            B: { x: Bx, y: By },
            theta3: theta3,
            theta4: theta4
        };
    };

    FourBarMechanism.prototype.footPosition = function (sol) {
        return {
            x: sol.B.x + this.legExtension * Math.cos(sol.theta4),
            y: sol.B.y + this.legExtension * Math.sin(sol.theta4)
        };
    };

    FourBarMechanism.prototype.transmissionAngle = function (sol) {
        var mu = Math.abs(sol.theta4 - sol.theta3);
        while (mu > Math.PI) mu = Math.abs(mu - 2 * Math.PI);
        return mu;
    };

    FourBarMechanism.prototype.groundLevel = function () {
        var maxFY = 0;
        for (var deg = 0; deg < 360; deg += 5) {
            var sol = this.solve(deg * Math.PI / 180);
            if (sol) {
                var foot = this.footPosition(sol);
                if (foot.y > maxFY) maxFY = foot.y;
            }
        }
        return maxFY > 0 ? maxFY : this.rocker * 2.5;
    };

    FourBarMechanism.prototype.isGrashof = function () {
        var bars = [this.crank, this.coupler, this.rocker, this.frame];
        bars.sort(function (a, b) { return a - b; });
        return bars[0] + bars[3] <= bars[1] + bars[2];
    };


    function GaitDynamics(mech, loadKg, crankSpeed, cogXOffset, cogYOffset) {
        this.mech = mech;
        this.loadKg = loadKg;
        this.crankSpeed = crankSpeed;
        this.cogXOffset = cogXOffset || 0;
        this.cogYOffset = cogYOffset || 0;
        this.bodyMass = 30;
        this.g = 9.81;
    }

    GaitDynamics.prototype.totalMass = function () {
        return this.bodyMass + this.loadKg;
    };

    GaitDynamics.prototype.compute = function (theta2) {
        var solL = this.mech.solve(theta2);
        var solR = this.mech.solve(theta2 + Math.PI);
        if (!solL || !solR) return null;

        var footL = this.mech.footPosition(solL);
        var footR = this.mech.footPosition(solR);
        var groundY = this.mech.groundLevel();

        var leftOnGround = footL.y >= groundY - 5;
        var rightOnGround = footR.y >= groundY - 5;

        var balance = this._balance(footL, footR, leftOnGround, rightOnGround, groundY);
        var mechanics = this._mechanics(solL, balance);
        var deadPoint = this._deadPoint(solL);
        var phase = this._phase(leftOnGround, rightOnGround);

        return {
            solLeft: solL,
            solRight: solR,
            leftFoot: footL,
            rightFoot: footR,
            leftOnGround: leftOnGround,
            rightOnGround: rightOnGround,
            groundY: groundY,
            legExt: this.mech.legExtension,
            phase: phase,
            cogX: balance.cogX,
            cogY: balance.cogY,
            cogHeightAboveGround: balance.cogHeight,
            tippingAngleDeg: balance.tippingAngleDeg,
            supportWidth: balance.supportWidth,
            stability: balance.stability,
            transAngle: mechanics.transAngle,
            transAngleDeg: mechanics.transAngleDeg,
            forceArm: mechanics.forceArm,
            torque: mechanics.torque,
            mechanicalAdvantage: mechanics.mechanicalAdvantage,
            deadPoint: deadPoint
        };
    };

    GaitDynamics.prototype._balance = function (footL, footR, leftOnGround, rightOnGround, groundY) {
        var d = this.mech.frame;
        var totalMass = this.totalMass();

        var loadCoGShift = this.loadKg * 0.08;
        var bodyCx = d / 2 + this.cogXOffset;
        var bodyCy = -10 + this.cogYOffset;

        var cogX = bodyCx;
        var cogY = bodyCy * 0.6 -
            loadCoGShift +
            footL.y * 0.07 * (leftOnGround ? 0.6 : 0.3) +
            footR.y * 0.07 * (rightOnGround ? 0.6 : 0.3);

        var supportL = leftOnGround ? Math.min(footL.x, footR.x) : footR.x;
        var supportR = rightOnGround ? Math.max(footL.x, footR.x) : footL.x;
        var supportWidth = Math.abs(supportR - supportL);
        var cogOffset = supportWidth > 1 ? Math.abs(cogX - (supportL + supportR) / 2) : d;

        var cogHeight = Math.abs(groundY - cogY);
        if (cogHeight < 1) cogHeight = 1;

        var tippingAngle = Math.atan2(supportWidth / 2, cogHeight);
        var tippingAngleDeg = tippingAngle * 180 / Math.PI;

        var staticStability = supportWidth > 1
            ? Math.max(0, Math.min(100, (1 - cogOffset / (supportWidth / 2)) * 100))
            : 0;

        var heightFactor = Math.pow(Math.tan(tippingAngle), 0.7);
        heightFactor = Math.max(0.05, Math.min(1.0, heightFactor));

        var dynamicDisturbance = this.loadKg * this.crankSpeed * 0.002;
        var dynamicPenalty = Math.min(30, dynamicDisturbance * (1 - heightFactor) * 100);

        var offsetPenalty = Math.abs(this.cogXOffset) * 0.5 + Math.abs(this.cogYOffset) * 0.3;
        dynamicPenalty += Math.min(15, offsetPenalty);

        var stability = staticStability * heightFactor - dynamicPenalty;
        stability = Math.max(0, Math.min(100, stability));

        if (!leftOnGround && !rightOnGround) stability = Math.min(stability, 15);

        return {
            cogX: cogX,
            cogY: cogY,
            cogHeight: cogHeight,
            supportWidth: supportWidth,
            tippingAngleDeg: tippingAngleDeg,
            stability: stability
        };
    };

    GaitDynamics.prototype._mechanics = function (solL, balance) {
        var r = this.mech.crank;
        var totalMass = this.totalMass();

        var transAngle = this.mech.transmissionAngle(solL);
        var transAngleDeg = transAngle * 180 / Math.PI;
        var forceArm = Math.abs(Math.sin(transAngle)) * r;
        var torque = totalMass * this.g * forceArm / 1000;
        var mechanicalAdvantage = transAngleDeg > 1 ? Math.sin(transAngle) : 0;

        return {
            transAngle: transAngle,
            transAngleDeg: transAngleDeg,
            forceArm: forceArm,
            torque: torque,
            mechanicalAdvantage: mechanicalAdvantage
        };
    };

    GaitDynamics.prototype._deadPoint = function (solL) {
        var mu = this.mech.transmissionAngle(solL);
        var muDeg = mu * 180 / Math.PI;
        var isDead = muDeg < 15 || muDeg > 165;
        var muFrom90 = Math.abs(muDeg - 90);
        var muNorm = muFrom90 / 90;
        var speedFactor = Math.max(0.08, 1.0 - muNorm * muNorm * 0.9);

        return {
            isDeadZone: isDead,
            muDeg: muDeg,
            speedFactor: speedFactor
        };
    };

    GaitDynamics.prototype._phase = function (leftOnGround, rightOnGround) {
        if (leftOnGround && rightOnGround) return '双支撑';
        if (leftOnGround) return '左支撑';
        if (rightOnGround) return '右支撑';
        return '腾空';
    };

    GaitDynamics.prototype.effectiveSpeed = function (data, baseSpeed, stallTimer, dt) {
        if (!data) return { speed: baseSpeed * 0.08, stallTimer: stallTimer + dt };

        var dp = data.deadPoint;
        var sf = dp.speedFactor;

        if (dp.isDeadZone) {
            if (stallTimer < 0.15) {
                sf = 0.05;
                stallTimer += dt;
            } else {
                sf = 0.3;
            }
        } else {
            stallTimer = 0;
        }

        var loadFactor = 1.0 + this.loadKg * 0.001;
        sf /= loadFactor;

        return { speed: baseSpeed * sf, stallTimer: stallTimer };
    };

    GaitDynamics.prototype.fullCycleSnapshots = function (stepDeg) {
        stepDeg = stepDeg || 5;
        var result = [];
        for (var deg = 0; deg < 360; deg += stepDeg) {
            var d = this.compute(deg * Math.PI / 180);
            if (d) {
                result.push({
                    crank_angle: deg,
                    left_foot_x: +d.leftFoot.x.toFixed(2),
                    left_foot_y: +d.leftFoot.y.toFixed(2),
                    right_foot_x: +d.rightFoot.x.toFixed(2),
                    right_foot_y: +d.rightFoot.y.toFixed(2),
                    cog_x: +d.cogX.toFixed(2),
                    cog_y: +d.cogY.toFixed(2),
                    cog_height: +d.cogHeightAboveGround.toFixed(2),
                    tipping_angle_deg: +d.tippingAngleDeg.toFixed(2),
                    trans_angle: +d.transAngle.toFixed(4),
                    trans_angle_deg: +d.transAngleDeg.toFixed(2),
                    force_arm: +d.forceArm.toFixed(2),
                    torque: +d.torque.toFixed(4),
                    stability: +d.stability.toFixed(2),
                    support_width: +d.supportWidth.toFixed(2),
                    mechanical_advantage: +d.mechanicalAdvantage.toFixed(4),
                    effective_speed: 0,
                    phase: d.phase
                });
            }
        }
        return result;
    };


    function AncientMachinery() {
        this.mainCanvas = document.getElementById('mainCanvas');
        this.mainCtx = this.mainCanvas.getContext('2d');
        this.gaitCanvas = document.getElementById('gaitCanvas');
        this.gaitCtx = this.gaitCanvas.getContext('2d');

        this.playing = true;
        this.crankAngle = 0;
        this.lastTime = 0;
        this.effectiveCrankSpeed = 0;
        this.deadPointStallTimer = 0;

        this.gaitHistory = [];
        this.footTrailLeft = [];
        this.footTrailRight = [];
        this.MAX_GAIT_HISTORY = 400;
        this.MAX_TRAIL = 120;

        this.curveViewerVisible = false;
        this.currentCurveType = 'torque';
        this.lastSnapshotParamsId = null;
        this.selectedComparisonIds = [];
        this.comparisonData = [];
        this.presets = [];
    }

    AncientMachinery.prototype.getParams = function () {
        return {
            crankLength: +document.getElementById('crankLength').value,
            couplerLength: +document.getElementById('couplerLength').value,
            rockerLength: +document.getElementById('rockerLength').value,
            frameLength: +document.getElementById('frameLength').value,
            crankSpeed: +document.getElementById('crankSpeed').value,
            loadKg: +document.getElementById('loadKg').value,
            cogXOffset: +document.getElementById('cogXOffset').value,
            cogYOffset: +document.getElementById('cogYOffset').value
        };
    };

    AncientMachinery.prototype.buildDynamics = function () {
        var p = this.getParams();
        var mech = new FourBarMechanism(p.crankLength, p.couplerLength, p.rockerLength, p.frameLength);
        return new GaitDynamics(mech, p.loadKg, p.crankSpeed, p.cogXOffset, p.cogYOffset);
    };

    AncientMachinery.prototype.resizeCanvases = function () {
        var area = this.mainCanvas.parentElement;
        this.mainCanvas.width = area.clientWidth;
        this.mainCanvas.height = area.clientHeight - 80;
        this.gaitCanvas.width = area.clientWidth;
        this.gaitCanvas.height = 80;
    };

    AncientMachinery.prototype.computeScale = function (mech) {
        var W = this.mainCanvas.width;
        var H = this.mainCanvas.height;
        var gl = mech.groundLevel();
        var mechWidth = mech.frame + mech.crank * 2 + 40;
        var mechHeight = gl + 40;
        var sx = (W * 0.65) / mechWidth;
        var sy = (H * 0.55) / mechHeight;
        return Math.min(sx, sy, 3.5);
    };

    AncientMachinery.prototype.animate = function (timestamp) {
        var self = this;
        if (!this.lastTime) this.lastTime = timestamp;
        var dt = Math.min((timestamp - this.lastTime) / 1000, 0.05);
        this.lastTime = timestamp;

        var params = this.getParams();
        var dynamics = this.buildDynamics();

        if (this.playing) {
            var dataForSpeed = dynamics.compute(this.crankAngle);
            var speedResult = dynamics.effectiveSpeed(dataForSpeed, params.crankSpeed, this.deadPointStallTimer, dt);
            this.effectiveCrankSpeed = speedResult.speed;
            this.deadPointStallTimer = speedResult.stallTimer;
            this.crankAngle += this.effectiveCrankSpeed * dt;
        }

        var data = dynamics.compute(this.crankAngle);
        if (data) data.effectiveSpeed = this.effectiveCrankSpeed;

        if (data && this.playing) {
            this.footTrailLeft.push({ x: data.leftFoot.x, y: data.leftFoot.y });
            this.footTrailRight.push({ x: data.rightFoot.x, y: data.rightFoot.y });
            if (this.footTrailLeft.length > this.MAX_TRAIL) this.footTrailLeft.shift();
            if (this.footTrailRight.length > this.MAX_TRAIL) this.footTrailRight.shift();

            this.gaitHistory.push({
                cogY: data.cogY,
                stability: data.stability,
                torque: data.torque,
                effectiveSpeed: this.effectiveCrankSpeed,
                transAngleDeg: data.transAngleDeg,
                phase: data.phase,
                angle: this.crankAngle
            });
            if (this.gaitHistory.length > this.MAX_GAIT_HISTORY) this.gaitHistory.shift();
        }

        this.drawMain(data, dynamics.mech, params);
        this.drawGaitStrip();
        this.updateUI(data);

        requestAnimationFrame(function (ts) { self.animate(ts); });
    };

    AncientMachinery.prototype.drawMain = function (data, mech, params) {
        var ctx = this.mainCtx;
        var W = this.mainCanvas.width;
        var H = this.mainCanvas.height;

        ctx.clearRect(0, 0, W, H);

        var bg = ctx.createLinearGradient(0, 0, 0, H);
        bg.addColorStop(0, '#1a1a2e');
        bg.addColorStop(0.5, '#161630');
        bg.addColorStop(1, '#0f0f23');
        ctx.fillStyle = bg;
        ctx.fillRect(0, 0, W, H);

        var scale = this.computeScale(mech);
        var cx = W * 0.5;
        var gl = data ? data.groundY : mech.groundLevel();
        var groundScreenY = H * 0.78;

        var originX = cx - (mech.frame / 2) * scale;
        var originY = groundScreenY - gl * scale;

        this._drawBackground(ctx, W, H, groundScreenY);

        ctx.save();
        ctx.translate(originX, originY);
        ctx.scale(scale, scale);

        if (data) {
            this._drawCoGOffsetIndicator(ctx, mech, data, params);
            this._drawFootTrails(ctx);
            this._drawLinkage(ctx, data.solLeft, data.leftFoot, true, data.groundY);
            this._drawLinkage(ctx, data.solRight, data.rightFoot, false, data.groundY);
            this._drawOxBody(ctx, mech, params, data);
            this._drawCoG(ctx, data);
            this._drawCrankIndicator(ctx, data.solLeft, mech);
            this._drawTransmissionArc(ctx, data);
        }

        ctx.restore();

        if (data) {
            this._drawDeadPointWarning(ctx, W, H, data);
        }

        this._drawInfoOverlay(ctx, W, H, data, params);
        this._drawLegend(ctx, W);
    };

    AncientMachinery.prototype._drawBackground = function (ctx, W, H, groundY) {
        ctx.strokeStyle = 'rgba(201,169,110,0.04)';
        ctx.lineWidth = 1;
        for (var x = 0; x < W; x += 40) {
            ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
        }
        for (var y = 0; y < H; y += 40) {
            ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
        }

        ctx.strokeStyle = '#5a4a30';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(0, groundY);
        ctx.lineTo(W, groundY);
        ctx.stroke();

        ctx.strokeStyle = 'rgba(90,74,48,0.25)';
        ctx.lineWidth = 1;
        for (var x = 0; x < W; x += 15) {
            ctx.beginPath();
            ctx.moveTo(x, groundY);
            ctx.lineTo(x - 8, groundY + 10);
            ctx.stroke();
        }

        var grd = ctx.createLinearGradient(0, groundY, 0, H);
        grd.addColorStop(0, 'rgba(90,74,48,0.1)');
        grd.addColorStop(1, 'rgba(90,74,48,0.02)');
        ctx.fillStyle = grd;
        ctx.fillRect(0, groundY, W, H - groundY);
    };

    AncientMachinery.prototype._drawCoGOffsetIndicator = function (ctx, mech, data, params) {
        if (Math.abs(params.cogXOffset) < 1 && Math.abs(params.cogYOffset) < 1) return;

        var d = mech.frame;
        var bodyCx = d / 2;
        var bodyCy = -10;
        var offsetCx = bodyCx + params.cogXOffset;
        var offsetCy = bodyCy + params.cogYOffset;

        ctx.strokeStyle = 'rgba(255,200,100,0.4)';
        ctx.lineWidth = 1;
        ctx.setLineDash([2, 2]);
        ctx.beginPath();
        ctx.moveTo(bodyCx, bodyCy);
        ctx.lineTo(offsetCx, offsetCy);
        ctx.stroke();
        ctx.setLineDash([]);

        ctx.fillStyle = 'rgba(255,200,100,0.6)';
        ctx.beginPath();
        ctx.arc(offsetCx, offsetCy, 4, 0, Math.PI * 2);
        ctx.fill();

        ctx.strokeStyle = 'rgba(255,255,255,0.3)';
        ctx.lineWidth = 0.5;
        ctx.beginPath();
        ctx.arc(offsetCx, offsetCy, 6, 0, Math.PI * 2);
        ctx.stroke();
    };

    AncientMachinery.prototype._drawFootTrails = function (ctx) {
        this._drawTrail(ctx, this.footTrailLeft, 'rgba(201,169,110,0.2)');
        this._drawTrail(ctx, this.footTrailRight, 'rgba(160,133,90,0.2)');
    };

    AncientMachinery.prototype._drawTrail = function (ctx, trail, color) {
        if (trail.length < 2) return;
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(trail[0].x, trail[0].y);
        for (var i = 1; i < trail.length; i++) ctx.lineTo(trail[i].x, trail[i].y);
        ctx.stroke();
    };

    AncientMachinery.prototype._drawLinkage = function (ctx, sol, foot, isLeft, groundY) {
        if (!sol) return;
        var barColor = isLeft ? '#c9a96e' : '#a0855a';
        var darkColor = isLeft ? '#8b7355' : '#6b5b3e';
        var legColor = isLeft ? '#d4a84b' : '#b8943f';

        ctx.lineCap = 'round';

        ctx.strokeStyle = darkColor; ctx.lineWidth = 3.5;
        ctx.beginPath(); ctx.moveTo(sol.O2.x, sol.O2.y); ctx.lineTo(sol.A.x, sol.A.y); ctx.stroke();

        ctx.strokeStyle = barColor; ctx.lineWidth = 2.5;
        ctx.beginPath(); ctx.moveTo(sol.A.x, sol.A.y); ctx.lineTo(sol.B.x, sol.B.y); ctx.stroke();

        ctx.strokeStyle = darkColor; ctx.lineWidth = 3.5;
        ctx.beginPath(); ctx.moveTo(sol.O4.x, sol.O4.y); ctx.lineTo(sol.B.x, sol.B.y); ctx.stroke();

        ctx.strokeStyle = legColor; ctx.lineWidth = 4.5;
        ctx.beginPath(); ctx.moveTo(sol.B.x, sol.B.y); ctx.lineTo(foot.x, foot.y); ctx.stroke();

        this._drawJoint(ctx, sol.O2.x, sol.O2.y, 6, '#6b3a1f', '#3a1f0f');
        this._drawJoint(ctx, sol.O4.x, sol.O4.y, 6, '#6b3a1f', '#3a1f0f');
        this._drawJoint(ctx, sol.A.x, sol.A.y, 4.5, barColor, darkColor);
        this._drawJoint(ctx, sol.B.x, sol.B.y, 4.5, barColor, darkColor);

        var onGround = foot.y >= groundY - 5;
        ctx.fillStyle = onGround ? '#e8c96a' : '#6b5b3e';
        ctx.beginPath(); ctx.arc(foot.x, foot.y, 5, 0, Math.PI * 2); ctx.fill();
        if (onGround) {
            ctx.strokeStyle = 'rgba(232,201,106,0.3)'; ctx.lineWidth = 1;
            ctx.beginPath(); ctx.arc(foot.x, foot.y, 8, 0, Math.PI * 2); ctx.stroke();
        }
    };

    AncientMachinery.prototype._drawJoint = function (ctx, x, y, r, outer, inner) {
        ctx.fillStyle = outer;
        ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = inner;
        ctx.beginPath(); ctx.arc(x, y, r * 0.45, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = 'rgba(255,255,255,0.15)'; ctx.lineWidth = 0.5;
        ctx.beginPath(); ctx.arc(x, y - r * 0.2, r * 0.3, 0, Math.PI * 2); ctx.stroke();
    };

    AncientMachinery.prototype._drawOxBody = function (ctx, mech, params, data) {
        var d = mech.frame;
        var bx = -20, by = -40, bw = d + 40, bh = 32;

        ctx.save();
        ctx.shadowColor = 'rgba(0,0,0,0.3)'; ctx.shadowBlur = 8; ctx.shadowOffsetY = 4;
        var bodyGrad = ctx.createLinearGradient(bx, by, bx, by + bh);
        bodyGrad.addColorStop(0, 'rgba(160,100,40,0.35)');
        bodyGrad.addColorStop(0.5, 'rgba(139,69,19,0.4)');
        bodyGrad.addColorStop(1, 'rgba(100,55,15,0.35)');
        ctx.fillStyle = bodyGrad;

        ctx.beginPath();
        ctx.moveTo(bx + 8, by);
        ctx.lineTo(bx + bw - 8, by);
        ctx.quadraticCurveTo(bx + bw + 4, by + bh / 2, bx + bw - 8, by + bh);
        ctx.lineTo(bx + 8, by + bh);
        ctx.quadraticCurveTo(bx - 4, by + bh / 2, bx + 8, by);
        ctx.closePath();
        ctx.fill();

        ctx.strokeStyle = '#8b5a2b'; ctx.lineWidth = 2; ctx.stroke();
        ctx.restore();

        ctx.strokeStyle = 'rgba(139,90,43,0.35)'; ctx.lineWidth = 0.8;
        for (var i = 1; i < 5; i++) {
            ctx.beginPath(); ctx.moveTo(bx + 12, by + bh * i / 5); ctx.lineTo(bx + bw - 12, by + bh * i / 5); ctx.stroke();
        }
        ctx.strokeStyle = 'rgba(139,90,43,0.2)'; ctx.lineWidth = 0.5;
        for (var i = 1; i < 3; i++) {
            ctx.beginPath(); ctx.moveTo(bx + bw * i / 3, by + 6); ctx.lineTo(bx + bw * i / 3, by + bh - 6); ctx.stroke();
        }

        ctx.fillStyle = '#c9a96e'; ctx.font = 'bold 13px "Microsoft YaHei", serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText('木牛', d / 2, by + bh / 2);

        var headCx = bx + bw + 8, headCy = by + bh * 0.3;
        ctx.fillStyle = 'rgba(139,69,19,0.4)';
        ctx.beginPath(); ctx.ellipse(headCx, headCy, 14, 10, -0.2, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = '#8b5a2b'; ctx.lineWidth = 1.5; ctx.stroke();
        ctx.fillStyle = '#1a1a2e';
        ctx.beginPath(); ctx.arc(headCx + 7, headCy - 2, 2, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = '#8b5a2b'; ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(headCx + 12, headCy - 3); ctx.lineTo(headCx + 18, headCy - 9);
        ctx.moveTo(headCx + 12, headCy + 1); ctx.lineTo(headCx + 18, headCy - 4); ctx.stroke();

        if (params.loadKg > 0) {
            var loadH = Math.min(params.loadKg / 200 * 22, 22);
            var lx = bx + 8, ly = by - loadH, lw = bw - 16;
            ctx.fillStyle = 'rgba(201,169,110,0.12)'; ctx.fillRect(lx, ly, lw, loadH);
            ctx.strokeStyle = 'rgba(201,169,110,0.35)'; ctx.lineWidth = 1; ctx.strokeRect(lx, ly, lw, loadH);
            ctx.strokeStyle = 'rgba(201,169,110,0.2)';
            for (var i = 1; i < 3; i++) { ctx.beginPath(); ctx.moveTo(lx, ly + loadH * i / 3); ctx.lineTo(lx + lw, ly + loadH * i / 3); ctx.stroke(); }
            ctx.fillStyle = 'rgba(201,169,110,0.75)'; ctx.font = '8px sans-serif';
            ctx.fillText(params.loadKg + 'kg', d / 2, ly + loadH / 2);
        }

        var tailX = bx - 4, tailY = by + bh * 0.4;
        ctx.strokeStyle = '#8b5a2b'; ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.moveTo(tailX, tailY); ctx.quadraticCurveTo(tailX - 12, tailY - 10, tailX - 8, tailY - 18); ctx.stroke();
    };

    AncientMachinery.prototype._drawCoG = function (ctx, data) {
        var cx = data.cogX, cy = data.cogY;
        ctx.strokeStyle = 'rgba(255,107,107,0.5)'; ctx.lineWidth = 1; ctx.setLineDash([3, 3]);
        ctx.beginPath(); ctx.moveTo(cx, -50); ctx.lineTo(cx, data.groundY); ctx.stroke();
        ctx.setLineDash([]);

        ctx.fillStyle = '#ff6b6b';
        ctx.beginPath(); ctx.moveTo(cx, cy - 6); ctx.lineTo(cx - 5, cy - 12); ctx.lineTo(cx + 5, cy - 12); ctx.closePath(); ctx.fill();
        ctx.beginPath(); ctx.arc(cx, cy - 12, 3, 0, Math.PI * 2); ctx.fill();

        ctx.strokeStyle = 'rgba(255,107,107,0.3)'; ctx.lineWidth = 1; ctx.setLineDash([2, 2]);
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx, data.groundY); ctx.stroke();
        ctx.setLineDash([]);

        ctx.fillStyle = 'rgba(255,107,107,0.5)';
        ctx.beginPath(); ctx.moveTo(cx, data.groundY); ctx.lineTo(cx - 4, data.groundY + 5); ctx.lineTo(cx + 4, data.groundY + 5); ctx.closePath(); ctx.fill();
    };

    AncientMachinery.prototype._drawCrankIndicator = function (ctx, sol, mech) {
        var r = mech.crank;
        var startA = Math.atan2(sol.A.y - sol.O2.y, sol.A.x - sol.O2.x);
        ctx.strokeStyle = 'rgba(100,200,100,0.5)'; ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.arc(sol.O2.x, sol.O2.y, r * 0.55, startA, startA + 0.6); ctx.stroke();

        var arrA = startA + 0.6;
        var arrX = sol.O2.x + r * 0.55 * Math.cos(arrA);
        var arrY = sol.O2.y + r * 0.55 * Math.sin(arrA);
        ctx.fillStyle = 'rgba(100,200,100,0.5)';
        ctx.beginPath();
        ctx.moveTo(arrX, arrY);
        ctx.lineTo(arrX - 4 * Math.cos(arrA - 0.6), arrY - 4 * Math.sin(arrA - 0.6));
        ctx.lineTo(arrX - 4 * Math.cos(arrA + 1.2), arrY - 4 * Math.sin(arrA + 1.2));
        ctx.closePath(); ctx.fill();
    };

    AncientMachinery.prototype._drawTransmissionArc = function (ctx, data) {
        var sol = data.solLeft;
        var mu = data.transAngle;
        var muDeg = data.transAngleDeg;

        ctx.strokeStyle = muDeg < 30 || muDeg > 150 ? 'rgba(255,80,80,0.4)' : 'rgba(100,200,100,0.4)';
        ctx.lineWidth = 1;
        var theta4start = sol.theta4;
        ctx.beginPath();
        ctx.arc(sol.B.x, sol.B.y, 10, theta4start, theta4start + mu, mu < 0);
        ctx.stroke();

        ctx.fillStyle = muDeg < 30 || muDeg > 150 ? 'rgba(255,80,80,0.6)' : 'rgba(100,200,100,0.6)';
        ctx.font = '7px sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        var labelAngle = theta4start + mu / 2;
        var labelR = 16;
        ctx.fillText(muDeg.toFixed(0) + '°', sol.B.x + labelR * Math.cos(labelAngle), sol.B.y + labelR * Math.sin(labelAngle));
    };

    AncientMachinery.prototype._drawDeadPointWarning = function (ctx, W, H, data) {
        if (!data.deadPoint.isDeadZone) return;

        var alpha = 0.12 + 0.08 * Math.sin(Date.now() / 150);
        ctx.fillStyle = 'rgba(255,50,50,' + alpha.toFixed(3) + ')';
        ctx.fillRect(0, 0, W, H);

        ctx.fillStyle = 'rgba(255,80,80,0.9)';
        ctx.font = 'bold 16px "Microsoft YaHei", sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'top';
        ctx.fillText('\u26A0 死点区域 传动角=' + data.deadPoint.muDeg.toFixed(1) + '°', W / 2, 130);
        ctx.font = '12px "Microsoft YaHei", sans-serif';
        ctx.fillStyle = 'rgba(255,150,150,0.8)';
        ctx.fillText('机械优势趋零 机构卡滞', W / 2, 152);
    };

    AncientMachinery.prototype._drawInfoOverlay = function (ctx, W, H, data, params) {
        if (!data) return;
        ctx.fillStyle = 'rgba(22,33,62,0.75)';
        var boxW = 180, boxH = 28, boxX = W - boxW - 15, boxY = 12;
        ctx.fillRect(boxX, boxY, boxW, boxH);
        ctx.strokeStyle = 'rgba(201,169,110,0.3)'; ctx.strokeRect(boxX, boxY, boxW, boxH);
        ctx.font = '11px "Microsoft YaHei", sans-serif'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
        var labels = ['曲柄', '连杆', '摇杆', '机架'];
        var vals = [params.crankLength, params.couplerLength, params.rockerLength, params.frameLength];
        var xPos = boxX + 8;
        for (var i = 0; i < 4; i++) {
            ctx.fillStyle = '#8a7e6b'; ctx.fillText(labels[i], xPos, boxY + boxH / 2); xPos += 28;
            ctx.fillStyle = '#c9a96e'; ctx.fillText(vals[i], xPos, boxY + boxH / 2); xPos += 22;
        }
    };

    AncientMachinery.prototype._drawLegend = function (ctx, W) {
        ctx.fillStyle = 'rgba(22,33,62,0.85)'; ctx.fillRect(12, 12, 130, 130);
        ctx.strokeStyle = 'rgba(201,169,110,0.3)'; ctx.lineWidth = 1; ctx.strokeRect(12, 12, 130, 130);
        ctx.font = '11px "Microsoft YaHei", sans-serif'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
        var items = [
            { color: '#c9a96e', label: '左连杆/左腿' },
            { color: '#a0855a', label: '右连杆/右腿' },
            { color: '#ff6b6b', label: '重心 (CoG)' },
            { color: '#64c864', label: '曲柄转向' },
            { color: '#8b5a2b', label: '木牛本体' },
            { color: 'rgba(100,200,100,0.6)', label: '传动角弧' }
        ];
        items.forEach(function (item, i) {
            ctx.fillStyle = item.color; ctx.fillRect(22, 27 + i * 18, 12, 8);
            ctx.fillStyle = '#e0d5c1'; ctx.fillText(item.label, 42, 31 + i * 18);
        });
    };

    AncientMachinery.prototype.drawGaitStrip = function () {
        var ctx = this.gaitCtx;
        var W = this.gaitCanvas.width, H = this.gaitCanvas.height;

        ctx.clearRect(0, 0, W, H);
        ctx.fillStyle = '#0f0f23'; ctx.fillRect(0, 0, W, H);

        ctx.strokeStyle = 'rgba(201,169,110,0.1)'; ctx.lineWidth = 1;
        var midY = H / 2;
        ctx.beginPath(); ctx.moveTo(0, midY); ctx.lineTo(W, midY); ctx.stroke();

        if (this.gaitHistory.length < 2) return;
        var n = this.gaitHistory.length;
        var xStep = W / this.MAX_GAIT_HISTORY;

        var curves = [
            { key: 'cogY', color: '#c9a96e', width: 1.5, scale: 0.8 },
            { key: 'stability', color: '#64c864', width: 1, scale: (H - 16) / 100, invert: true },
            { key: 'torque', color: 'rgba(255,107,107,0.5)', width: 1, scale: (H - 16) / 50, invert: true },
            { key: 'effectiveSpeed', color: 'rgba(100,200,255,0.5)', width: 1, scale: (H - 16) / 6, invert: true }
        ];

        curves.forEach(function (c) {
            ctx.strokeStyle = c.color; ctx.lineWidth = c.width;
            ctx.beginPath();
            for (var i = 0; i < n; i++) {
                var x = (this.MAX_GAIT_HISTORY - n + i) * xStep;
                var val = this.gaitHistory[i][c.key] || 0;
                var y = c.invert ? (H - 8 - val * c.scale) : (midY - val * c.scale);
                if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
            }
            ctx.stroke();
        }.bind(this));

        ctx.font = '10px "Microsoft YaHei", sans-serif'; ctx.textAlign = 'left';
        ctx.fillStyle = '#c9a96e'; ctx.fillText('重心起伏', 5, 12);
        ctx.fillStyle = '#64c864'; ctx.fillText('稳定性%', 65, 12);
        ctx.fillStyle = 'rgba(255,107,107,0.7)'; ctx.fillText('力矩', 125, 12);
        ctx.fillStyle = 'rgba(100,200,255,0.7)'; ctx.fillText('转速', 165, 12);
        ctx.fillStyle = 'rgba(200,200,200,0.5)'; ctx.fillText('传动角°', 210, 12);
    };

    AncientMachinery.prototype.updateUI = function (data) {
        if (!data) return;

        function setVal(id, val, cls) {
            var el = document.getElementById(id);
            if (el) {
                el.textContent = val;
                el.className = 'value' + (cls ? ' ' + cls : '');
            }
        }

        setVal('torqueVal', data.torque.toFixed(2) + ' N·m');
        setVal('stabilityVal', data.stability.toFixed(1) + '%',
            data.stability > 70 ? 'good' : data.stability > 40 ? 'warn' : 'bad');
        setVal('cogHeightVal', data.cogHeightAboveGround.toFixed(1) + ' mm');
        setVal('tipAngleVal', data.tippingAngleDeg.toFixed(1) + '°',
            data.tippingAngleDeg > 20 ? 'good' : data.tippingAngleDeg > 10 ? 'warn' : 'bad');

        var transEl = document.getElementById('transAngleVal');
        if (transEl) {
            transEl.textContent = data.transAngleDeg.toFixed(1) + '°';
            transEl.className = 'value ' +
                (data.transAngleDeg < 15 || data.transAngleDeg > 165 ? 'bad' :
                data.transAngleDeg < 30 || data.transAngleDeg > 150 ? 'warn' : 'good');
        }

        setVal('mechAdvVal', data.mechanicalAdvantage.toFixed(3));

        var angleDeg = ((this.crankAngle * 180 / Math.PI) % 360 + 360) % 360;
        setVal('angleVal', angleDeg.toFixed(1) + '°');
        setVal('phaseVal', data.phase);

        var stride = Math.abs(data.leftFoot.x - data.rightFoot.x);
        setVal('strideVal', stride.toFixed(1) + ' mm');

        var dot = document.getElementById('stabilityDot');
        if (dot) {
            if (data.stability > 70) dot.style.background = '#64c864';
            else if (data.stability > 40) dot.style.background = '#c9a96e';
            else dot.style.background = '#ff6b6b';
        }
    };

    AncientMachinery.prototype.togglePlay = function () {
        this.playing = !this.playing;
        var btn = document.getElementById('btnPlay');
        btn.textContent = this.playing ? '⏸ 暂停' : '▶ 播放';
        btn.classList.toggle('active', this.playing);
    };

    AncientMachinery.prototype.resetSim = function () {
        this.crankAngle = 0;
        this.gaitHistory = [];
        this.footTrailLeft = [];
        this.footTrailRight = [];
        this.lastTime = 0;
        this.effectiveCrankSpeed = 0;
        this.deadPointStallTimer = 0;
        showToast('模拟已重置');
    };

    AncientMachinery.prototype.saveParams = function () {
        var p = this.getParams();
        var name = '参数_' + new Date().toLocaleTimeString('zh-CN');
        fetch('/api/params', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({
                name: name,
                crank_length: p.crankLength,
                coupler_length: p.couplerLength,
                rocker_length: p.rockerLength,
                frame_length: p.frameLength,
                load_kg: p.loadKg,
                crank_speed: p.crankSpeed,
                cog_x_offset: p.cogXOffset,
                cog_y_offset: p.cogYOffset
            })
        }).then(function (r) { return r.json(); }).then(function (res) {
            if (res.warnings && res.warnings.length) {
                showToast('⚠ ' + res.warnings.join('; '), 'warn');
            } else {
                showToast('✓ 参数已保存 (ID=' + res.id + ')');
            }
            loadSavedParams();
            loadComparisonList();
        }).catch(function (err) {
            showToast('✗ 保存失败: ' + err.message, 'error');
        });
    };

    AncientMachinery.prototype.captureSnapshot = function () {
        var self = this;
        var dynamics = this.buildDynamics();
        var p = this.getParams();
        var snapshots = dynamics.fullCycleSnapshots(5);

        var name = '快照_' + new Date().toLocaleTimeString('zh-CN');
        fetch('/api/params', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({
                name: name,
                crank_length: p.crankLength,
                coupler_length: p.couplerLength,
                rocker_length: p.rockerLength,
                frame_length: p.frameLength,
                load_kg: p.loadKg,
                crank_speed: p.crankSpeed,
                cog_x_offset: p.cogXOffset,
                cog_y_offset: p.cogYOffset
            })
        }).then(function (r) { return r.json(); }).then(function (result) {
            return fetch('/api/snapshots', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ params_id: result.id, snapshots: snapshots })
            });
        }).then(function (r) { return r.json(); }).then(function (result) {
            self.lastSnapshotParamsId = result.analysis ? result.analysis : null;
            showToast('✓ 快照已保存: ' + result.count + '个数据点, ' + result.curves + '条曲线');
            loadSavedParams();
            loadComparisonList();
            if (self.curveViewerVisible) {
                loadCurveData(result.analysis ? result.analysis.params_id : null);
            }
        }).catch(function (err) {
            showToast('✗ 快照保存失败: ' + err.message, 'error');
        });
    };

    AncientMachinery.prototype.toggleCurveViewer = function () {
        this.curveViewerVisible = !this.curveViewerVisible;
        var modal = document.getElementById('curveModal');
        modal.classList.toggle('visible', this.curveViewerVisible);
        if (this.curveViewerVisible) {
            if (!document.getElementById('curveSelector').children.length) {
                initCurveSelector();
            }
            loadComparisonList();
            if (this.lastSnapshotParamsId) {
                loadCurveData(this.lastSnapshotParamsId);
            }
        }
    };

    AncientMachinery.prototype.runAnalysis = function () {
        var self = this;
        var dynamics = this.buildDynamics();
        var snapshots = dynamics.fullCycleSnapshots(5);

        fetch('/api/analyze', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ snapshots: snapshots })
        }).then(function (r) { return r.json(); }).then(function (analysis) {
            displayAnalysis(analysis);
            showToast('✓ 运动分析完成');
        }).catch(function (err) {
            showToast('✗ 分析失败: ' + err.message, 'error');
        });
    };


    var machinery = new AncientMachinery();

    function showToast(msg, type) {
        var toast = document.getElementById('toast');
        toast.textContent = msg;
        toast.style.borderColor = type === 'error' ? '#ff6b6b' : type === 'warn' ? '#e8a94b' : '#64c864';
        toast.style.color = type === 'error' ? '#ff6b6b' : type === 'warn' ? '#e8a94b' : '#64c864';
        toast.classList.add('visible');
        setTimeout(function () { toast.classList.remove('visible'); }, 2500);
    }

    function updateSliderDisplays() {
        var p = machinery.getParams();
        document.getElementById('crankLengthVal').textContent = p.crankLength + 'mm';
        document.getElementById('couplerLengthVal').textContent = p.couplerLength + 'mm';
        document.getElementById('rockerLengthVal').textContent = p.rockerLength + 'mm';
        document.getElementById('frameLengthVal').textContent = p.frameLength + 'mm';
        document.getElementById('crankSpeedVal').textContent = p.crankSpeed + ' rad/s';
        document.getElementById('loadKgVal').textContent = p.loadKg + ' kg';
        document.getElementById('cogXOffsetVal').textContent = p.cogXOffset + ' mm';
        document.getElementById('cogYOffsetVal').textContent = p.cogYOffset + ' mm';
    }

    window.togglePlay = function () { machinery.togglePlay(); };
    window.resetSim = function () { machinery.resetSim(); };
    window.saveParams = function () { machinery.saveParams(); };
    window.captureSnapshot = function () { machinery.captureSnapshot(); };
    window.toggleCurveViewer = function () { machinery.toggleCurveViewer(); };
    window.runAnalysis = function () { machinery.runAnalysis(); };

    function loadPresets() {
        fetch('/api/presets').then(function (r) { return r.json(); }).then(function (data) {
            machinery.presets = data;
            var presetSelect = document.getElementById('presetSelect');
            var typeSelect = document.getElementById('presetType');

            typeSelect.innerHTML = '<option value="">全部类型</option>';
            var types = Array.from(new Set(data.map(function (p) { return p.type; })));
            types.forEach(function (t) {
                var opt = document.createElement('option');
                opt.value = t;
                opt.textContent = TYPE_NAMES[t] || t;
                typeSelect.appendChild(opt);
            });

            presetSelect.innerHTML = '<option value="">-- 选择古代机械 --</option>';
            data.forEach(function (p) {
                var opt = document.createElement('option');
                opt.value = p.id;
                opt.textContent = p.name;
                presetSelect.appendChild(opt);
            });

            typeSelect.addEventListener('change', function () {
                var filtered = typeSelect.value
                    ? data.filter(function (p) { return p.type === typeSelect.value; })
                    : data;
                presetSelect.innerHTML = '<option value="">-- 选择古代机械 --</option>';
                filtered.forEach(function (p) {
                    var opt = document.createElement('option');
                    opt.value = p.id;
                    opt.textContent = p.name;
                    presetSelect.appendChild(opt);
                });
            });

            presetSelect.addEventListener('change', function () {
                if (!presetSelect.value) return;
                var preset = data.find(function (p) { return p.id === parseInt(presetSelect.value); });
                if (preset) applyPreset(preset);
            });
        });
    }

    function applyPreset(preset) {
        document.getElementById('crankLength').value = preset.crank_length;
        document.getElementById('couplerLength').value = preset.coupler_length;
        document.getElementById('rockerLength').value = preset.rocker_length;
        document.getElementById('frameLength').value = preset.frame_length;
        document.getElementById('crankSpeed').value = preset.crank_speed;
        document.getElementById('loadKg').value = preset.load_kg;
        document.getElementById('cogXOffset').value = preset.cog_x_offset || 0;
        document.getElementById('cogYOffset').value = preset.cog_y_offset || 0;
        updateSliderDisplays();

        var info = document.getElementById('presetInfo');
        info.innerHTML =
            '<span class="tag">' + (TYPE_NAMES[preset.type] || preset.type) + '</span>' +
            '<span class="tag">' + (preset.era || '') + '</span>' +
            '<span class="tag">' + (preset.inventor || '') + '</span><br>' +
            (preset.description || '');
    }

    function loadSavedParams() {
        fetch('/api/params').then(function (r) { return r.json(); }).then(function (data) {
            var list = document.getElementById('savedList');
            if (data.length === 0) {
                list.innerHTML = '<div style="font-size:10px;color:#8a7e6b;text-align:center;">暂无保存的参数</div>';
                return;
            }
            list.innerHTML = '';
            data.forEach(function (item) {
                var div = document.createElement('div');
                div.className = 'saved-item';
                div.innerHTML = '<span>' + item.name + '</span><span class="del" data-id="' + item.id + '">✕</span>';
                div.querySelector('span:first-child').addEventListener('click', function () {
                    document.getElementById('crankLength').value = item.crank_length;
                    document.getElementById('couplerLength').value = item.coupler_length;
                    document.getElementById('rockerLength').value = item.rocker_length;
                    document.getElementById('frameLength').value = item.frame_length;
                    document.getElementById('loadKg').value = item.load_kg;
                    document.getElementById('crankSpeed').value = item.crank_speed;
                    document.getElementById('cogXOffset').value = item.cog_x_offset || 0;
                    document.getElementById('cogYOffset').value = item.cog_y_offset || 0;
                    updateSliderDisplays();
                    showToast('已加载: ' + item.name);
                });
                div.querySelector('.del').addEventListener('click', function (e) {
                    e.stopPropagation();
                    fetch('/api/params/' + item.id, { method: 'DELETE' }).then(function () {
                        loadSavedParams();
                        loadComparisonList();
                        showToast('参数已删除');
                    });
                });
                list.appendChild(div);
            });
        });
    }

    function initCurveSelector() {
        var sel = document.getElementById('curveSelector');
        var types = [
            { key: 'torque', label: '力矩' },
            { key: 'stability', label: '稳定性' },
            { key: 'trans_angle_deg', label: '传动角' },
            { key: 'mechanical_advantage', label: '机械优势' },
            { key: 'cog_height', label: '重心高度' },
            { key: 'force_arm', label: '力臂' }
        ];
        types.forEach(function (t) {
            var btn = document.createElement('button');
            btn.className = 'btn' + (t.key === machinery.currentCurveType ? ' sel' : '');
            btn.textContent = t.label;
            btn.dataset.type = t.key;
            btn.addEventListener('click', function () {
                machinery.currentCurveType = t.key;
                sel.querySelectorAll('.btn').forEach(function (b) { b.classList.remove('sel'); });
                btn.classList.add('sel');
                if (machinery.selectedComparisonIds.length > 0) {
                    drawComparisonCurves();
                } else if (machinery.lastSnapshotParamsId) {
                    loadCurveData(machinery.lastSnapshotParamsId);
                }
            });
            sel.appendChild(btn);
        });
    }

    function loadComparisonList() {
        fetch('/api/params').then(function (r) { return r.json(); }).then(function (data) {
            var list = document.getElementById('compareItems');
            if (data.length === 0) {
                list.innerHTML = '<div style="font-size:10px;color:#8a7e6b;">请先保存参数快照</div>';
                return;
            }
            list.innerHTML = '';
            data.slice(0, 10).forEach(function (item, idx) {
                if (idx >= COMPARE_COLORS.length) return;
                var div = document.createElement('div');
                div.className = 'compare-item';
                div.innerHTML =
                    '<span class="color-swatch" style="background:' + COMPARE_COLORS[idx] + '"></span>' +
                    '<input type="checkbox" data-id="' + item.id + '" id="cmp_' + item.id + '">' +
                    '<label for="cmp_' + item.id + '">' + item.name + '</label>';
                div.querySelector('input').addEventListener('change', function () {
                    handleComparisonToggle(item.id, this.checked);
                });
                list.appendChild(div);
            });
        });
    }

    function handleComparisonToggle(id, checked) {
        var idx = machinery.selectedComparisonIds.indexOf(id);
        if (checked && idx < 0) {
            if (machinery.selectedComparisonIds.length >= 5) {
                showToast('⚠ 最多选择5个进行对比', 'warn');
                return;
            }
            machinery.selectedComparisonIds.push(id);
        } else if (!checked && idx >= 0) {
            machinery.selectedComparisonIds.splice(idx, 1);
        }

        if (machinery.selectedComparisonIds.length >= 2) {
            drawComparisonCurves();
        } else if (machinery.selectedComparisonIds.length === 0 && machinery.lastSnapshotParamsId) {
            loadCurveData(machinery.lastSnapshotParamsId);
        } else if (machinery.selectedComparisonIds.length === 1) {
            loadCurveData(machinery.selectedComparisonIds[0]);
        }
    }

    function loadCurveData(paramsId) {
        if (!paramsId) {
            var canvas = document.getElementById('curveCanvas');
            var ctx = canvas.getContext('2d');
            ctx.clearRect(0, 0, canvas.width, canvas.height);
            return;
        }
        fetch('/api/curves/' + paramsId + '/' + machinery.currentCurveType)
            .then(function (r) { return r.json(); })
            .then(function (curve) {
                if (!curve) return;
                drawCurveChart([{ curve: curve, color: '#c9a96e', name: '当前' }]);
                updateCurveStats(curve);
            });
    }

    function drawComparisonCurves() {
        var ids = machinery.selectedComparisonIds;
        var promises = ids.map(function (id, idx) {
            return fetch('/api/curves/' + id + '/' + machinery.currentCurveType)
                .then(function (r) { return r.json(); })
                .then(function (curve) {
                    return { curve: curve, color: COMPARE_COLORS[idx], id: id };
                });
        });

        Promise.all(promises).then(function (results) {
            var valid = results.filter(function (r) { return r.curve; });
            drawCurveChart(valid);

            if (valid.length > 0) {
                updateCurveStats(valid[0].curve);
            }
        });
    }

    function drawCurveChart(datasets) {
        var canvas = document.getElementById('curveCanvas');
        var ctx = canvas.getContext('2d');
        var W = canvas.width, H = canvas.height;

        ctx.clearRect(0, 0, W, H);
        ctx.fillStyle = '#0f0f23';
        ctx.fillRect(0, 0, W, H);

        if (!datasets || !datasets.length || !datasets[0].curve) return;

        var padL = 40, padR = 10, padT = 15, padB = 25;
        var chartW = W - padL - padR;
        var chartH = H - padT - padB;

        ctx.strokeStyle = 'rgba(201,169,110,0.15)';
        ctx.lineWidth = 1;
        for (var i = 0; i <= 4; i++) {
            var y = padT + chartH * i / 4;
            ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
        }
        for (var i = 0; i <= 6; i++) {
            var x = padL + chartW * i / 6;
            ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, H - padB); ctx.stroke();
        }

        var allValues = [];
        datasets.forEach(function (ds) {
            if (ds.curve && ds.curve.value_data) {
                allValues = allValues.concat(ds.curve.value_data);
            }
        });
        var minV = Math.min.apply(null, allValues);
        var maxV = Math.max.apply(null, allValues);
        var rangeV = maxV - minV || 1;

        datasets.forEach(function (ds) {
            if (!ds.curve || !ds.curve.angle_data) return;
            ctx.strokeStyle = ds.color;
            ctx.lineWidth = 2;
            ctx.beginPath();
            for (var i = 0; i < ds.curve.angle_data.length; i++) {
                var x = padL + (ds.curve.angle_data[i] / 360) * chartW;
                var y = padT + chartH - ((ds.curve.value_data[i] - minV) / rangeV) * chartH;
                if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
            }
            ctx.stroke();
        });

        ctx.fillStyle = '#8a7e6b';
        ctx.font = '9px sans-serif';
        ctx.textAlign = 'right';
        ctx.textBaseline = 'middle';
        for (var i = 0; i <= 4; i++) {
            var val = minV + rangeV * (4 - i) / 4;
            ctx.fillText(val.toFixed(1), padL - 4, padT + chartH * i / 4);
        }

        ctx.textAlign = 'center';
        ctx.textBaseline = 'top';
        for (var i = 0; i <= 6; i++) {
            ctx.fillText((i * 60) + '°', padL + chartW * i / 6, H - padB + 4);
        }

        if (datasets.length > 1) {
            ctx.fillStyle = '#e0d5c1';
            ctx.font = '10px "Microsoft YaHei", sans-serif';
            ctx.textAlign = 'left';
            var ly = padT + 8;
            datasets.forEach(function (ds, i) {
                ctx.fillStyle = ds.color;
                ctx.fillRect(padL + 8, ly + i * 14, 10, 6);
                ctx.fillStyle = '#e0d5c1';
                var name = ds.name || ('参数#' + ds.id);
                ctx.fillText(name, padL + 22, ly + i * 14 + 3);
            });
        }
    }

    function updateCurveStats(curve) {
        var stats = document.getElementById('curveStats');
        stats.innerHTML = '';
        var items = [
            { label: '峰值', val: curve.max_value.toFixed(3) },
            { label: '谷值', val: curve.min_value.toFixed(3) },
            { label: '均值', val: curve.avg_value.toFixed(3) },
            { label: '标准差', val: curve.std_dev.toFixed(4) },
            { label: '脉动率', val: (curve.pulsation * 100).toFixed(1) + '%' }
        ];
        items.forEach(function (item) {
            var div = document.createElement('div');
            div.className = 'stat-item';
            div.innerHTML = '<span class="stat-label">' + item.label + '</span><span class="stat-val">' + item.val + '</span>';
            stats.appendChild(div);
        });
    }

    function displayAnalysis(analysis) {
        var panel = document.getElementById('analysisPanel');
        var data = analysis.analysis || analysis;
        var metric_defs = [
            { key: 'energy_efficiency', label: '能量效率', format: 'pct' },
            { key: 'avg_torque', label: '平均力矩', format: 'val', unit: 'N·m' },
            { key: 'peak_torque', label: '峰值力矩', format: 'val', unit: 'N·m' },
            { key: 'torque_pulsation', label: '力矩脉动', format: 'pct' },
            { key: 'avg_mech_adv', label: '平均机械优势', format: 'val' },
            { key: 'min_trans_angle', label: '最小传动角', format: 'val', unit: '°' },
            { key: 'dead_point_count', label: '死点数量', format: 'int' },
            { key: 'avg_stability', label: '平均稳定性', format: 'pct' },
            { key: 'min_stability', label: '最小稳定性', format: 'pct' },
            { key: 'avg_cog_height', label: '平均重心高度', format: 'val', unit: 'mm' },
            { key: 'stride_length', label: '步长', format: 'val', unit: 'mm' },
            { key: 'gait_cycle_time', label: '步态周期', format: 'val', unit: 's' }
        ];

        panel.innerHTML = '';
        metric_defs.forEach(function (def) {
            var val = data[def.key];
            var displayVal = '';
            if (def.format === 'pct') {
                displayVal = (val * 100).toFixed(1) + '%';
            } else if (def.format === 'int') {
                displayVal = val.toFixed(0);
            } else {
                displayVal = val.toFixed(3) + (def.unit ? ' ' + def.unit : '');
            }

            var statusClass = '';
            if (def.key === 'energy_efficiency' || def.key === 'avg_stability' || def.key === 'min_stability' || def.key === 'avg_mech_adv' || def.key === 'min_trans_angle') {
                statusClass = val >= 0.7 ? 'good' : val >= 0.4 ? 'warn' : 'bad';
            } else if (def.key === 'dead_point_count' || def.key === 'torque_pulsation') {
                statusClass = val <= 0.1 ? 'good' : val <= 0.3 ? 'warn' : 'bad';
            }

            var div = document.createElement('div');
            div.className = 'metric-row';
            div.innerHTML =
                '<span class="metric-label">' + def.label + '</span>' +
                '<span class="metric-value ' + statusClass + '">' + displayVal + '</span>';
            panel.appendChild(div);
        });

        var summary = document.createElement('div');
        summary.className = 'analysis-summary';
        var overall = data.energy_efficiency * 0.35 + data.avg_stability * 0.25 + (1 - data.dead_point_count / 100) * 0.25 + (1 - data.torque_pulsation) * 0.15;
        overall = Math.max(0, Math.min(1, overall));
        var grade = overall >= 0.8 ? '优秀' : overall >= 0.6 ? '良好' : overall >= 0.4 ? '合格' : '不足';
        var gradeClass = overall >= 0.8 ? 'good' : overall >= 0.6 ? '' : overall >= 0.4 ? 'warn' : 'bad';
        summary.innerHTML = '<span class="summary-label">综合评价</span><span class="summary-grade ' + gradeClass + '">' + grade + '</span>';
        panel.appendChild(summary);
    }

    var resizeTimer;
    window.addEventListener('resize', function () {
        clearTimeout(resizeTimer);
        resizeTimer = setTimeout(function () {
            machinery.resizeCanvases();
        }, 150);
    });

    document.addEventListener('DOMContentLoaded', function () {
        document.querySelectorAll('input[type="range"]').forEach(function (el) {
            el.addEventListener('input', updateSliderDisplays);
        });

        var btnAnalysis = document.getElementById('btnAnalysis');
        if (btnAnalysis) {
            btnAnalysis.addEventListener('click', function () {
                machinery.runAnalysis();
            });
        }

        var curveModal = document.getElementById('curveModal');
        if (curveModal) {
            var closeBtn = curveModal.querySelector('.modal-close');
            if (closeBtn) {
                closeBtn.addEventListener('click', function () {
                    machinery.toggleCurveViewer();
                });
            }
        }

        machinery.resizeCanvases();
        updateSliderDisplays();
        loadPresets();
        loadSavedParams();
        requestAnimationFrame(function (ts) { machinery.animate(ts); });
    });

})();