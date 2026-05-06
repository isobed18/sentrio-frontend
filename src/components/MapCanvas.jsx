import { useEffect, useRef, useState, useCallback } from 'react'
import './MapCanvas.css'

const ROSLIB = window.ROSLIB

export default function MapCanvas({ ros, connectionState, addLog }) {
  const canvasRef = useRef(null)
  const containerRef = useRef(null)
  const [mapInfo, setMapInfo] = useState(null)
  const [robotMode, setRobotMode] = useState('—')
  const [navState, setNavState] = useState({ state: '—', has_goal: false, scan_count: 0 })
  const [goalDisplay, setGoalDisplay] = useState(null)
  const [pathLength, setPathLength] = useState(0)
  const [robotPose, setRobotPose] = useState({ x: 0, y: 0, yaw: 0 })
  const [kroki, setKroki] = useState(null)

  // Render durumunu ref'lerde tutuyoruz, böylece her topic geldiğinde re-render gerekmiyor.
  const stateRef = useRef({
    map: null,
    odom: { x: 0, y: 0, yaw: 0 },
    path: [],
    goal: null,
  })
  const goalPubRef = useRef(null)

  // ───── Çizim fonksiyonu ──────────────────────────────────────────────
  const draw = useCallback(() => {
    const canvas = canvasRef.current
    if (!canvas) return
    const map = stateRef.current.map
    if (!map) return

    const w = map.info.width
    const h = map.info.height
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w
      canvas.height = h
    }
    const ctx = canvas.getContext('2d')

    // Harita zemini
    const data = map.data
    const isBase64 = typeof data === 'string'
    const decoded = isBase64 ? atob(data) : data
    const img = ctx.createImageData(w, h)
    for (let row = 0; row < h; row++) {
      for (let col = 0; col < w; col++) {
        const mapIdx = col + (h - row - 1) * w
        let val = isBase64 ? decoded.charCodeAt(mapIdx) : data[mapIdx]
        // ROS OccupancyGrid gönderirken -1 (unknown) bazen uint8 array'de 255 olarak gelir.
        if (val > 127) val -= 256
        
        const px = (row * w + col) * 4
        if (val === -1) { 
          // Bilinmeyen alan: Şeffaf (arkaplan rengi görünsün)
          img.data[px+3] = 0 
        } else if (val === 0) { 
          // Boş alan (Free space): Hafif aydınlık slate mavisi
          img.data[px]=30;  img.data[px+1]=41;  img.data[px+2]=59; 
          img.data[px+3]=255 
        } else if (val >= 50) { 
          // Engel (Obstacle): Parlak Neon Cyan
          img.data[px]=0;   img.data[px+1]=235; img.data[px+2]=200; 
          img.data[px+3]=255 
        } else { 
          // Ara değerler: Koyu gri/mavi
          img.data[px]=40;  img.data[px+1]=60;  img.data[px+2]=80; 
          img.data[px+3]=255 
        }
      }
    }
    ctx.putImageData(img, 0, 0)

    const res = map.info.resolution
    const ox  = map.info.origin.position.x
    const oy  = map.info.origin.position.y
    const worldToPx = (wx, wy) => ({
      x: (wx - ox) / res,
      y: h - 1 - (wy - oy) / res,
    })

    // Yol (turuncu — engel cyan/blue, çakışma olmasın)
    const path = stateRef.current.path
    if (path.length > 1) {
      ctx.beginPath()
      ctx.strokeStyle = '#fb923c'
      ctx.lineWidth = 2
      path.forEach((p, i) => {
        const q = worldToPx(p.pose.position.x, p.pose.position.y)
        if (i === 0) ctx.moveTo(q.x, q.y); else ctx.lineTo(q.x, q.y)
      })
      ctx.stroke()
    }

    // Hedef
    const goal = stateRef.current.goal
    if (goal) {
      const q = worldToPx(goal.x, goal.y)
      ctx.beginPath()
      ctx.arc(q.x, q.y, 3, 0, 2*Math.PI)
      ctx.fillStyle = '#fbbf24'
      ctx.fill()
      ctx.beginPath()
      ctx.arc(q.x, q.y, 6, 0, 2*Math.PI)
      ctx.strokeStyle = 'rgba(251,191,36,0.6)'
      ctx.lineWidth = 1
      ctx.stroke()
    }

    // Robot
    const odom = stateRef.current.odom
    const r = worldToPx(odom.x, odom.y)
    ctx.beginPath()
    ctx.arc(r.x, r.y, 3, 0, 2*Math.PI)
    ctx.fillStyle = '#3b82f6'
    ctx.fill()
    ctx.beginPath()
    ctx.moveTo(r.x, r.y)
    ctx.lineTo(r.x + 6 * Math.cos(-odom.yaw), r.y + 6 * Math.sin(-odom.yaw))
    ctx.strokeStyle = '#3b82f6'
    ctx.lineWidth = 1.5
    ctx.stroke()
  }, [])

  // ───── Topic abonelikleri ────────────────────────────────────────────
  useEffect(() => {
    if (!ros || connectionState !== 'connected') return
    const topics = []

    const mapT = new ROSLIB.Topic({ ros, name: '/map', messageType: 'nav_msgs/OccupancyGrid' })
    mapT.subscribe((msg) => {
      stateRef.current.map = msg
      setMapInfo({
        width: msg.info.width,
        height: msg.info.height,
        resolution: msg.info.resolution.toFixed(3),
        timestamp: new Date().toLocaleTimeString('tr-TR'),
      })
      draw()
    })
    topics.push(mapT)

    // Robot konumu navigator_state JSON'dan okunur. Navigator MAP frame'inde
    // (Cartographer TF) okuduğu pose'u zaten yayınlıyor — single source of truth.
    // /odom (spawn-relative ground truth) ve TFClient (tf2_web_republisher
    // bağımlılığı) kullanılmıyor.

    const krokiT = new ROSLIB.Topic({ ros, name: '/kroki_ready', messageType: 'std_msgs/String' })
    krokiT.subscribe((msg) => {
      try {
        const d = JSON.parse(msg.data)
        setKroki(d)
        addLog(`Kroki üretildi: ${d.width_mm}×${d.height_mm} mm`, 'success')
      } catch (e) {}
    })
    topics.push(krokiT)

    const pathT = new ROSLIB.Topic({ ros, name: '/planned_path', messageType: 'nav_msgs/Path' })
    pathT.subscribe((msg) => {
      stateRef.current.path = msg.poses || []
      let len = 0
      for (let i = 1; i < stateRef.current.path.length; i++) {
        const a = stateRef.current.path[i-1].pose.position
        const b = stateRef.current.path[i].pose.position
        len += Math.hypot(b.x - a.x, b.y - a.y)
      }
      setPathLength(len)
      draw()
    })
    topics.push(pathT)

    const stateT = new ROSLIB.Topic({ ros, name: '/navigator_state', messageType: 'std_msgs/String' })
    stateT.subscribe((msg) => {
      try {
        const d = JSON.parse(msg.data)
        setNavState(d)
        // Robot pose burada — navigator MAP frame'de (Cartographer TF) okur
        if (typeof d.robot_x === 'number') {
          stateRef.current.odom = { x: d.robot_x, y: d.robot_y, yaw: d.robot_yaw }
          setRobotPose({ x: d.robot_x, y: d.robot_y, yaw: d.robot_yaw })
          draw()
        }
        if (!d.has_goal) {
          stateRef.current.goal = null
          setGoalDisplay(null)
        }
      } catch (e) {}
    })
    topics.push(stateT)

    const wanderT = new ROSLIB.Topic({ ros, name: '/wander_state', messageType: 'std_msgs/String' })
    wanderT.subscribe((msg) => {
      try {
        const d = JSON.parse(msg.data)
        setNavState({ state: 'WANDER ' + d.state, scan_count: d.best_sector, has_goal: false })
      } catch (e) {}
    })
    topics.push(wanderT)

    const modeT = new ROSLIB.Topic({ ros, name: '/robot_mode', messageType: 'std_msgs/String' })
    modeT.subscribe((msg) => setRobotMode(msg.data))
    topics.push(modeT)

    // Goal pose publisher
    goalPubRef.current = new ROSLIB.Topic({
      ros, name: '/goal_pose', messageType: 'geometry_msgs/PoseStamped'
    })

    addLog('SLAM/odom/path/state topiclerine abone olundu.', 'info')

    return () => {
      topics.forEach(t => { try { t.unsubscribe() } catch (e) {} })
      goalPubRef.current = null
    }
  }, [ros, connectionState, addLog, draw])

  // ───── Tıklama → /goal_pose ──────────────────────────────────────────
  const handleClick = useCallback((event) => {
    const map = stateRef.current.map
    const canvas = canvasRef.current
    if (!map || !canvas || !goalPubRef.current) {
      addLog('Önce harita yüklenmeli.', 'warning')
      return
    }
    const rect = canvas.getBoundingClientRect()
    const sx = canvas.width  / rect.width
    const sy = canvas.height / rect.height
    const px = (event.clientX - rect.left) * sx
    const py = (event.clientY - rect.top)  * sy

    const res = map.info.resolution
    const ox = map.info.origin.position.x
    const oy = map.info.origin.position.y
    const mapY = map.info.height - 1 - py
    const wx = ox + px * res
    const wy = oy + mapY * res

    stateRef.current.goal = { x: wx, y: wy }
    setGoalDisplay({ x: wx, y: wy })

    const msg = new ROSLIB.Message({
      header: { frame_id: 'map', stamp: { sec: Math.floor(Date.now()/1000), nanosec: 0 } },
      pose:   { position: { x: wx, y: wy, z: 0.0 }, orientation: { x:0, y:0, z:0, w:1 } }
    })
    goalPubRef.current.publish(msg)
    addLog(`Hedef: (${wx.toFixed(2)}, ${wy.toFixed(2)}) m`, 'success')
    draw()
  }, [addLog, draw])

  // ───── Mod renkleri ──────────────────────────────────────────────────
  const modeBadge = (() => {
    const m = (robotMode || '').toUpperCase()
    if (m.includes('OFFLINE') || m === 'AUTONOMOUS') return { txt: 'OFFLINE WANDER', cls: 'mode-offline' }
    if (m.includes('MANUAL')) return { txt: 'MANUEL', cls: 'mode-manual' }
    if (m.includes('STOP') || m.includes('SAFETY')) return { txt: 'E-STOP', cls: 'mode-stop' }
    if (m === '—' || !m) return { txt: 'ONLINE', cls: 'mode-online' }
    return { txt: m, cls: 'mode-online' }
  })()

  const stateBadge = (() => {
    const s = (navState.state || '—').toUpperCase()
    if (s.includes('SCANNING'))         return { cls: 'state-scanning' }
    if (s.includes('MOVING'))           return { cls: 'state-moving' }
    if (s.includes('GOAL'))             return { cls: 'state-goal' }
    if (s.includes('COMPLETE'))         return { cls: 'state-complete' }
    if (s.includes('WANDER'))           return { cls: 'state-wander' }
    return { cls: '' }
  })()

  // Manuel kroki tetik
  const saveKroki = useCallback(() => {
    if (!ros) return
    const pub = new ROSLIB.Topic({ ros, name: '/save_kroki', messageType: 'std_msgs/Empty' })
    pub.publish(new ROSLIB.Message({}))
    addLog('Manuel kroki tetiği gönderildi', 'info')
  }, [ros, addLog])

  // Hedef iptal — navigator scan moduna doner
  const cancelGoal = useCallback(() => {
    if (!ros) return
    const pub = new ROSLIB.Topic({ ros, name: '/cancel_goal', messageType: 'std_msgs/Empty' })
    pub.publish(new ROSLIB.Message({}))
    stateRef.current.goal = null
    stateRef.current.path = []
    setGoalDisplay(null)
    setPathLength(0)
    draw()
    addLog('Hedef iptal edildi.', 'warn')
  }, [ros, addLog, draw])

  const downloadKroki = useCallback(() => {
    if (!kroki) return
    const blob = new Blob([JSON.stringify(kroki, null, 2)], { type: 'application/json' })
    const url = URL.createObjectURL(blob)
    const a = document.createElement('a')
    a.href = url
    a.download = 'sentrio_kroki.json'
    a.click()
    URL.revokeObjectURL(url)
  }, [kroki])

  return (
    <div className="map-wrapper" ref={containerRef}>
      <div className="map-overlay-bar">
        <span className={`map-pill ${modeBadge.cls}`}>● {modeBadge.txt}</span>
        <span className={`map-pill ${stateBadge.cls}`}>{navState.state}</span>
        <span className="map-pill">📍 {(robotPose.x*1000).toFixed(0)}, {(robotPose.y*1000).toFixed(0)} mm</span>
        {goalDisplay && (
          <span className="map-pill map-pill-goal">
            🎯 {(goalDisplay.x*1000).toFixed(0)}, {(goalDisplay.y*1000).toFixed(0)} mm
          </span>
        )}
        {pathLength > 0 && (
          <span className="map-pill map-pill-path">📏 {(pathLength*1000).toFixed(0)} mm</span>
        )}
        {kroki && (
          <span className="map-pill map-pill-kroki" onClick={downloadKroki} style={{cursor:'pointer'}}>
            📐 {kroki.width_mm}×{kroki.height_mm} mm — indir
          </span>
        )}
        <button onClick={cancelGoal} className="map-kroki-btn" style={{background:'rgba(239,68,68,0.18)', color:'#fca5a5', borderColor:'rgba(239,68,68,0.4)'}}>🧹 Hedef İptal</button>
        <button onClick={saveKroki} className="map-kroki-btn">💾 Kroki Kaydet</button>
      </div>
      <div className="map-hint mono">🎯 Haritaya tıkla → robot oraya gitsin (A* ile)</div>
      <div className="map-canvas-container">
        <canvas
          ref={canvasRef}
          id="map-canvas"
          width={200}
          height={200}
          className="map-canvas"
          onClick={handleClick}
          style={{ cursor: 'crosshair' }}
        />
        {connectionState !== 'connected' && (
          <div className="map-overlay">
            <div className="map-overlay-content">
              <div className="map-overlay-icon">
                <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.5" width="40" height="40">
                  <circle cx="12" cy="12" r="10" strokeDasharray="4 3" />
                  <path d="M12 8v4l2.5 2.5" />
                </svg>
              </div>
              <p>WebSocket bağlantısı bekleniyor...</p>
              <span className="map-overlay-sub">rosbridge_suite → ws://localhost:9090</span>
            </div>
          </div>
        )}
      </div>
      {mapInfo && (
        <div className="map-info mono">
          <span>{mapInfo.width}×{mapInfo.height}px</span>
          <span className="map-info-sep">•</span>
          <span>{mapInfo.resolution} m/px</span>
          <span className="map-info-sep">•</span>
          <span>{mapInfo.timestamp}</span>
        </div>
      )}
    </div>
  )
}
