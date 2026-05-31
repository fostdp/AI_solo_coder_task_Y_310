const express = require('express');
const path = require('path');
const fs = require('fs');
const initSqlJs = require('sql.js');

const app = express();
const PORT = 3000;

app.use(express.json({ limit: '10mb' }));
app.use(express.static(path.join(__dirname, 'public')));

app.use((req, res, next) => {
    res.header('Access-Control-Allow-Origin', '*');
    res.header('Access-Control-Allow-Methods', 'GET, POST, PUT, DELETE, OPTIONS');
    res.header('Access-Control-Allow-Headers', 'Content-Type, Authorization');
    if (req.method === 'OPTIONS') return res.sendStatus(200);
    next();
});

const DB_PATH = path.join(__dirname, 'data', 'muniuma.db');
let db = null;

const ANCIENT_PRESETS = [
    {
        name: '木牛流马(标准型)',
        type: 'transport',
        description: '三国时期诸葛亮创制，用于山地粮草运输',
        crank_length: 30,
        coupler_length: 90,
        rocker_length: 65,
        frame_length: 80,
        load_kg: 100,
        crank_speed: 1.2,
        cog_x_offset: 0,
        cog_y_offset: -5,
        era: '三国·蜀汉',
        inventor: '诸葛亮'
    },
    {
        name: '木牛流马(重载型)',
        type: 'transport',
        description: '加强型四杆机构，负载能力提升40%',
        crank_length: 35,
        coupler_length: 100,
        rocker_length: 75,
        frame_length: 90,
        load_kg: 180,
        crank_speed: 0.8,
        cog_x_offset: -5,
        cog_y_offset: -8,
        era: '三国·蜀汉',
        inventor: '诸葛亮'
    },
    {
        name: '指南车(转向型)',
        type: 'navigation',
        description: '黄帝时期创制，利用差动齿轮指示方向',
        crank_length: 25,
        coupler_length: 80,
        rocker_length: 55,
        frame_length: 70,
        load_kg: 30,
        crank_speed: 2.0,
        cog_x_offset: 5,
        cog_y_offset: -3,
        era: '上古·黄帝',
        inventor: '风后'
    },
    {
        name: '记里鼓车(计量型)',
        type: 'metering',
        description: '汉代发明，自动记录行驶里程',
        crank_length: 28,
        coupler_length: 85,
        rocker_length: 60,
        frame_length: 75,
        load_kg: 50,
        crank_speed: 1.8,
        cog_x_offset: 0,
        cog_y_offset: -4,
        era: '东汉',
        inventor: '张衡'
    },
    {
        name: '龙骨水车(提水型)',
        type: 'irrigation',
        description: '东汉毕岚发明，用于农田灌溉提水',
        crank_length: 40,
        coupler_length: 120,
        rocker_length: 90,
        frame_length: 110,
        load_kg: 80,
        crank_speed: 1.0,
        cog_x_offset: -8,
        cog_y_offset: -10,
        era: '东汉',
        inventor: '毕岚'
    },
    {
        name: '水碓(加工型)',
        type: 'processing',
        description: '汉代发明，利用水力舂米去壳',
        crank_length: 45,
        coupler_length: 110,
        rocker_length: 85,
        frame_length: 100,
        load_kg: 120,
        crank_speed: 0.6,
        cog_x_offset: 10,
        cog_y_offset: -12,
        era: '西汉',
        inventor: '桓谭'
    },
    {
        name: '连弩(军事型)',
        type: 'military',
        description: '诸葛连弩，一次发射十箭',
        crank_length: 20,
        coupler_length: 70,
        rocker_length: 50,
        frame_length: 60,
        load_kg: 20,
        crank_speed: 3.0,
        cog_x_offset: 3,
        cog_y_offset: -2,
        era: '三国·蜀汉',
        inventor: '诸葛亮'
    }
];

function rowsToObjects(result) {
    if (!result.length || !result[0].values.length) return [];
    const cols = result[0].columns;
    return result[0].values.map(r => {
        const obj = {};
        cols.forEach((c, i) => obj[c] = r[i]);
        return obj;
    });
}

function validateParams(params, required) {
    const errors = [];
    for (const field of required) {
        if (params[field] === undefined || params[field] === null) {
            errors.push(`缺少必需参数: ${field}`);
        }
    }
    return errors.length > 0 ? errors : null;
}

function validateFourBarParams(p) {
    const errors = [];
    if (p.crank_length < 10 || p.crank_length > 100) errors.push('曲柄长度应在10-100mm');
    if (p.coupler_length < 40 || p.coupler_length > 200) errors.push('连杆长度应在40-200mm');
    if (p.rocker_length < 30 || p.rocker_length > 150) errors.push('摇杆长度应在30-150mm');
    if (p.frame_length < 30 || p.frame_length > 200) errors.push('机架长度应在30-200mm');
    if (p.load_kg < 0 || p.load_kg > 500) errors.push('负载应在0-500kg');
    if (p.crank_speed < 0.1 || p.crank_speed > 10) errors.push('转速应在0.1-10 rad/s');
    const bars = [p.crank_length, p.coupler_length, p.rocker_length, p.frame_length].sort((a, b) => a - b);
    if (bars[0] + bars[3] > bars[1] + bars[2] + 1e-6) {
        errors.push('警告: 不满足Grashof条件，曲柄无法整周回转');
    }
    return errors.length > 0 ? errors : null;
}

async function initDB() {
    const SQL = await initSqlJs();
    const dir = path.dirname(DB_PATH);
    if (!fs.existsSync(dir)) fs.mkdirSync(dir, { recursive: true });

    if (fs.existsSync(DB_PATH)) {
        const buf = fs.readFileSync(DB_PATH);
        db = new SQL.Database(buf);
    } else {
        db = new SQL.Database();
    }

    db.run(`
        CREATE TABLE IF NOT EXISTS ancient_mechanisms (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            name TEXT NOT NULL UNIQUE,
            type TEXT NOT NULL,
            description TEXT,
            crank_length REAL NOT NULL,
            coupler_length REAL NOT NULL,
            rocker_length REAL NOT NULL,
            frame_length REAL NOT NULL,
            load_kg REAL NOT NULL,
            crank_speed REAL NOT NULL,
            cog_x_offset REAL DEFAULT 0,
            cog_y_offset REAL DEFAULT 0,
            era TEXT,
            inventor TEXT,
            created_at TEXT DEFAULT (datetime('now'))
        )
    `);

    const count = db.exec('SELECT COUNT(*) as c FROM ancient_mechanisms');
    if (!count[0] || count[0].values[0][0] === 0) {
        const stmt = db.prepare(
            'INSERT INTO ancient_mechanisms (name, type, description, crank_length, coupler_length, rocker_length, frame_length, load_kg, crank_speed, cog_x_offset, cog_y_offset, era, inventor) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)'
        );
        for (const preset of ANCIENT_PRESETS) {
            stmt.run([preset.name, preset.type, preset.description, preset.crank_length, preset.coupler_length, preset.rocker_length, preset.frame_length, preset.load_kg, preset.crank_speed, preset.cog_x_offset, preset.cog_y_offset, preset.era, preset.inventor]);
        }
        stmt.free();
    }

    db.run(`
        CREATE TABLE IF NOT EXISTS mechanism_params (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            name TEXT NOT NULL,
            crank_length REAL NOT NULL,
            coupler_length REAL NOT NULL,
            rocker_length REAL NOT NULL,
            frame_length REAL NOT NULL,
            load_kg REAL NOT NULL,
            crank_speed REAL NOT NULL,
            cog_x_offset REAL DEFAULT 0,
            cog_y_offset REAL DEFAULT 0,
            created_at TEXT DEFAULT (datetime('now'))
        )
    `);

    db.run(`
        CREATE TABLE IF NOT EXISTS gait_snapshots (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            params_id INTEGER NOT NULL,
            crank_angle REAL NOT NULL,
            left_foot_x REAL NOT NULL,
            left_foot_y REAL NOT NULL,
            right_foot_x REAL NOT NULL,
            right_foot_y REAL NOT NULL,
            cog_x REAL NOT NULL,
            cog_y REAL NOT NULL,
            cog_height REAL NOT NULL,
            tipping_angle_deg REAL NOT NULL,
            trans_angle REAL NOT NULL,
            trans_angle_deg REAL NOT NULL,
            force_arm REAL NOT NULL,
            torque REAL NOT NULL,
            stability REAL NOT NULL,
            support_width REAL NOT NULL,
            mechanical_advantage REAL NOT NULL,
            effective_speed REAL NOT NULL,
            phase TEXT NOT NULL,
            created_at TEXT DEFAULT (datetime('now')),
            FOREIGN KEY (params_id) REFERENCES mechanism_params(id)
        )
    `);

    db.run(`
        CREATE TABLE IF NOT EXISTS torque_curves (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            params_id INTEGER NOT NULL,
            curve_type TEXT NOT NULL,
            angle_data TEXT NOT NULL,
            value_data TEXT NOT NULL,
            min_val REAL NOT NULL,
            max_val REAL NOT NULL,
            avg_val REAL NOT NULL,
            created_at TEXT DEFAULT (datetime('now')),
            FOREIGN KEY (params_id) REFERENCES mechanism_params(id)
        )
    `);

    db.run(`
        CREATE TABLE IF NOT EXISTS motion_analysis (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            params_id INTEGER NOT NULL UNIQUE,
            energy_efficiency REAL NOT NULL,
            average_torque REAL NOT NULL,
            peak_torque REAL NOT NULL,
            torque_ripple REAL NOT NULL,
            min_trans_angle REAL NOT NULL,
            dead_point_count INTEGER NOT NULL,
            dead_point_total_deg REAL NOT NULL,
            stride_length REAL NOT NULL,
            gait_frequency REAL NOT NULL,
            avg_stability REAL NOT NULL,
            min_stability REAL NOT NULL,
            double_support_ratio REAL NOT NULL,
            single_support_ratio REAL NOT NULL,
            created_at TEXT DEFAULT (datetime('now')),
            FOREIGN KEY (params_id) REFERENCES mechanism_params(id)
        )
    `);

    saveDB();
}

function saveDB() {
    const data = db.export();
    const buf = Buffer.from(data);
    fs.writeFileSync(DB_PATH, buf);
}

app.use((err, req, res, next) => {
    console.error('Server Error:', err);
    res.status(500).json({ error: '服务器内部错误', message: err.message });
});

app.get('/api/presets', (req, res) => {
    try {
        const type = req.query.type;
        let sql = 'SELECT * FROM ancient_mechanisms ORDER BY era';
        const params = [];
        if (type) {
            sql = 'SELECT * FROM ancient_mechanisms WHERE type = ? ORDER BY era';
            params.push(type);
        }
        const rows = db.exec(sql, params);
        res.json(rowsToObjects(rows));
    } catch (err) {
        res.status(500).json({ error: '获取预设失败', message: err.message });
    }
});

app.get('/api/presets/types', (req, res) => {
    try {
        const rows = db.exec('SELECT DISTINCT type FROM ancient_mechanisms');
        const types = rowsToObjects(rows).map(r => r.type);
        res.json({ types, count: types.length });
    } catch (err) {
        res.status(500).json({ error: '获取类型失败', message: err.message });
    }
});

app.get('/api/params', (req, res, next) => {
    try {
        const rows = db.exec('SELECT * FROM mechanism_params ORDER BY created_at DESC');
        res.json(rowsToObjects(rows));
    } catch (err) { next(err); }
});

app.post('/api/params', (req, res, next) => {
    try {
        const errors = validateParams(req.body, ['name', 'crank_length', 'coupler_length', 'rocker_length', 'frame_length', 'load_kg', 'crank_speed']);
        if (errors) return res.status(400).json({ error: '参数校验失败', errors });

        const validation = validateFourBarParams(req.body);
        if (validation && validation.some(e => !e.startsWith('警告'))) {
            return res.status(400).json({ error: '机构参数非法', errors: validation });
        }

        const { name, crank_length, coupler_length, rocker_length, frame_length, load_kg, crank_speed, cog_x_offset = 0, cog_y_offset = 0 } = req.body;
        db.run(
            'INSERT INTO mechanism_params (name, crank_length, coupler_length, rocker_length, frame_length, load_kg, crank_speed, cog_x_offset, cog_y_offset) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)',
            [name, crank_length, coupler_length, rocker_length, frame_length, load_kg, crank_speed, cog_x_offset, cog_y_offset]
        );
        const lastId = db.exec('SELECT last_insert_rowid() as id');
        const id = lastId[0].values[0][0];
        saveDB();

        res.json({
            id, message: '参数已保存',
            warnings: validation ? validation.filter(e => e.startsWith('警告')) : []
        });
    } catch (err) { next(err); }
});

app.delete('/api/params/:id', (req, res, next) => {
    try {
        const id = parseInt(req.params.id);
        db.run('DELETE FROM mechanism_params WHERE id = ?', [id]);
        db.run('DELETE FROM gait_snapshots WHERE params_id = ?', [id]);
        db.run('DELETE FROM torque_curves WHERE params_id = ?', [id]);
        db.run('DELETE FROM motion_analysis WHERE params_id = ?', [id]);
        saveDB();
        res.json({ message: '参数已删除' });
    } catch (err) { next(err); }
});

app.get('/api/snapshots/:paramsId', (req, res, next) => {
    try {
        const id = parseInt(req.params.paramsId);
        const rows = db.exec('SELECT * FROM gait_snapshots WHERE params_id = ? ORDER BY crank_angle ASC', [id]);
        res.json(rowsToObjects(rows));
    } catch (err) { next(err); }
});

app.post('/api/snapshots', (req, res, next) => {
    try {
        const { params_id, snapshots } = req.body;
        if (!params_id || !snapshots || !snapshots.length) {
            return res.status(400).json({ error: '缺少必需参数' });
        }

        db.run('DELETE FROM gait_snapshots WHERE params_id = ?', [params_id]);
        db.run('DELETE FROM torque_curves WHERE params_id = ?', [params_id]);
        db.run('DELETE FROM motion_analysis WHERE params_id = ?', [params_id]);

        const stmt = db.prepare(
            'INSERT INTO gait_snapshots (params_id, crank_angle, left_foot_x, left_foot_y, right_foot_x, right_foot_y, cog_x, cog_y, cog_height, tipping_angle_deg, trans_angle, trans_angle_deg, force_arm, torque, stability, support_width, mechanical_advantage, effective_speed, phase) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)'
        );
        for (const s of snapshots) {
            stmt.run([
                params_id, s.crank_angle, s.left_foot_x, s.left_foot_y,
                s.right_foot_x, s.right_foot_y, s.cog_x, s.cog_y, s.cog_height,
                s.tipping_angle_deg, s.trans_angle, s.trans_angle_deg,
                s.force_arm, s.torque, s.stability, s.support_width,
                s.mechanical_advantage, s.effective_speed || 0, s.phase
            ]);
        }
        stmt.free();

        const curveFields = [
            { type: 'torque', key: 'torque' },
            { type: 'stability', key: 'stability' },
            { type: 'trans_angle_deg', key: 'trans_angle_deg' },
            { type: 'mechanical_advantage', key: 'mechanical_advantage' },
            { type: 'cog_height', key: 'cog_height' },
            { type: 'force_arm', key: 'force_arm' }
        ];

        const angles = snapshots.map(s => s.crank_angle);
        const angleData = JSON.stringify(angles);

        for (const cf of curveFields) {
            const values = snapshots.map(s => s[cf.key]);
            const minVal = Math.min(...values);
            const maxVal = Math.max(...values);
            const avgVal = values.reduce((a, b) => a + b, 0) / values.length;
            db.run(
                'INSERT INTO torque_curves (params_id, curve_type, angle_data, value_data, min_val, max_val, avg_val) VALUES (?, ?, ?, ?, ?, ?, ?)',
                [params_id, cf.type, angleData, JSON.stringify(values), minVal, maxVal, avgVal]
            );
        }

        const analysis = computeMotionAnalysis(snapshots);
        db.run(
            'INSERT INTO motion_analysis (params_id, energy_efficiency, average_torque, peak_torque, torque_ripple, min_trans_angle, dead_point_count, dead_point_total_deg, stride_length, gait_frequency, avg_stability, min_stability, double_support_ratio, single_support_ratio) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
            [
                params_id, analysis.energy_efficiency, analysis.average_torque,
                analysis.peak_torque, analysis.torque_ripple, analysis.min_trans_angle,
                analysis.dead_point_count, analysis.dead_point_total_deg,
                analysis.stride_length, analysis.gait_frequency,
                analysis.avg_stability, analysis.min_stability,
                analysis.double_support_ratio, analysis.single_support_ratio
            ]
        );

        saveDB();
        res.json({
            message: '步态快照、力矩曲线与运动分析已保存',
            count: snapshots.length,
            curves: curveFields.length,
            analysis: analysis
        });
    } catch (err) { next(err); }
});

function computeMotionAnalysis(snapshots) {
    if (!snapshots || !snapshots.length) return null;

    const n = snapshots.length;
    const stepDeg = 360 / n;

    const torques = snapshots.map(s => s.torque);
    const avgTorque = torques.reduce((a, b) => a + b, 0) / n;
    const peakTorque = Math.max(...torques);
    const minTorque = Math.min(...torques);
    const torquePulsation = avgTorque > 0 ? (peakTorque - minTorque) / (2 * avgTorque) : 0;

    const transAngles = snapshots.map(s => s.trans_angle_deg);
    const minTransAngle = Math.min(...transAngles);

    const mechAdvs = snapshots.map(s => s.mechanical_advantage);
    const avgMechAdv = mechAdvs.reduce((a, b) => a + b, 0) / n;

    const cogHeights = snapshots.map(s => s.cog_height);
    const avgCogHeight = cogHeights.reduce((a, b) => a + b, 0) / n;

    let deadPointCount = 0;
    let deadPointDeg = 0;
    for (const s of snapshots) {
        if (s.trans_angle_deg < 15 || s.trans_angle_deg > 165) {
            deadPointDeg += stepDeg;
        }
    }
    let inDead = false;
    for (let i = 0; i < n; i++) {
        const s = snapshots[i];
        const isDead = s.trans_angle_deg < 15 || s.trans_angle_deg > 165;
        if (isDead && !inDead) {
            deadPointCount++;
            inDead = true;
        } else if (!isDead) {
            inDead = false;
        }
    }

    const strides = snapshots.map(s => Math.abs(s.right_foot_x - s.left_foot_x));
    const strideLength = Math.max(...strides) - Math.min(...strides);

    const first = snapshots[0];
    let crankSpeed = 1.5;
    if (first.params_id) {
        const params = db.exec('SELECT * FROM mechanism_params WHERE id = ?', [first.params_id]);
        if (params[0] && params[0].values[0]) {
            crankSpeed = params[0].values[0][7] || 1.5;
        }
    } else if (first.crank_speed) {
        crankSpeed = first.crank_speed;
    }
    const gaitCycleTime = crankSpeed > 0 ? (2 * Math.PI) / crankSpeed : 0;

    const stabilities = snapshots.map(s => s.stability);
    const avgStability = stabilities.reduce((a, b) => a + b, 0) / n;
    const minStability = Math.min(...stabilities);

    let doubleCount = 0, singleCount = 0;
    for (const s of snapshots) {
        if (s.phase === '双支撑') doubleCount++;
        else if (s.phase === '左支撑' || s.phase === '右支撑') singleCount++;
    }

    const energyEfficiency = peakTorque > 0 ? avgTorque / peakTorque : 0;

    return {
        energy_efficiency: +energyEfficiency.toFixed(4),
        avg_torque: +avgTorque.toFixed(4),
        peak_torque: +peakTorque.toFixed(4),
        torque_pulsation: +torquePulsation.toFixed(4),
        avg_mech_adv: +avgMechAdv.toFixed(4),
        min_trans_angle: +minTransAngle.toFixed(2),
        dead_point_count: deadPointCount,
        avg_stability: +(avgStability / 100).toFixed(4),
        min_stability: +(minStability / 100).toFixed(4),
        avg_cog_height: +avgCogHeight.toFixed(2),
        stride_length: +strideLength.toFixed(2),
        gait_cycle_time: +gaitCycleTime.toFixed(3)
    };
}

app.get('/api/curves/:paramsId', (req, res, next) => {
    try {
        const id = parseInt(req.params.paramsId);
        const rows = db.exec('SELECT * FROM torque_curves WHERE params_id = ? ORDER BY curve_type', [id]);
        const raw = rowsToObjects(rows);
        const result = raw.map(r => ({
            ...r,
            angle_data: JSON.parse(r.angle_data),
            value_data: JSON.parse(r.value_data)
        }));
        res.json(result);
    } catch (err) { next(err); }
});

app.get('/api/curves/:paramsId/:curveType', (req, res, next) => {
    try {
        const id = parseInt(req.params.paramsId);
        const rows = db.exec('SELECT * FROM torque_curves WHERE params_id = ? AND curve_type = ?', [id, req.params.curveType]);
        const raw = rowsToObjects(rows);
        if (raw.length === 0) return res.json(null);
        const r = raw[0];
        res.json({
            ...r,
            angle_data: JSON.parse(r.angle_data),
            value_data: JSON.parse(r.value_data)
        });
    } catch (err) { next(err); }
});

app.get('/api/analysis/:paramsId', (req, res, next) => {
    try {
        const id = parseInt(req.params.paramsId);
        const rows = db.exec('SELECT * FROM motion_analysis WHERE params_id = ?', [id]);
        const result = rowsToObjects(rows);
        if (result.length === 0) {
            const snapRows = db.exec('SELECT * FROM gait_snapshots WHERE params_id = ? ORDER BY crank_angle ASC', [id]);
            const snaps = rowsToObjects(snapRows);
            if (snaps.length > 0) {
                const analysis = computeMotionAnalysis(snaps);
                return res.json(analysis);
            }
            return res.json(null);
        }
        res.json(result[0]);
    } catch (err) { next(err); }
});

app.post('/api/analyze', (req, res, next) => {
    try {
        const snapshots = req.body.snapshots;
        if (!snapshots || !snapshots.length) {
            return res.status(400).json({ error: '缺少步态快照数据' });
        }
        const analysis = computeMotionAnalysis(snapshots);
        res.json(analysis);
    } catch (err) { next(err); }
});

app.get('/api/compare/:ids', (req, res, next) => {
    try {
        const ids = req.params.ids.split(',').map(Number);
        if (ids.length < 2 || ids.length > 5) {
            return res.status(400).json({ error: '需要2-5个参数组ID进行对比' });
        }
        const results = [];
        for (const id of ids) {
            const snapRows = db.exec('SELECT * FROM gait_snapshots WHERE params_id = ? ORDER BY crank_angle ASC', [id]);
            const snaps = rowsToObjects(snapRows);
            if (snaps.length > 0) {
                const analysis = computeMotionAnalysis(snaps);
                const paramRows = db.exec('SELECT id, name, crank_length, coupler_length, rocker_length, frame_length, load_kg FROM mechanism_params WHERE id = ?', [id]);
                const params = rowsToObjects(paramRows)[0];
                results.push({ params_id: id, params, analysis });
            }
        }
        res.json({ count: results.length, comparisons: results });
    } catch (err) { next(err); }
});

app.get('/api/health', (req, res) => {
    res.json({ status: 'ok', timestamp: new Date().toISOString(), db: db ? 'connected' : 'disconnected' });
});

app.get('/', (req, res) => {
    res.sendFile(path.join(__dirname, 'public', 'index.html'));
});

initDB().then(() => {
    app.listen(PORT, () => {
        console.log(`木牛流马步态模拟服务器已启动: http://localhost:${PORT}`);
        console.log(`古代机械预设已加载: ${ANCIENT_PRESETS.length} 种`);
        console.log(`健康检查: http://localhost:${PORT}/api/health`);
    });
}).catch(err => {
    console.error('数据库初始化失败:', err);
    process.exit(1);
});
