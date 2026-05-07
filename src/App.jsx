import { useState, useEffect, useRef, useCallback } from 'react'
import Header from './components/Header.jsx'
import ConnectionStatus from './components/ConnectionStatus.jsx'
import MapCanvas from './components/MapCanvas.jsx'
import ControlPad from './components/ControlPad.jsx'
import DebugConsole from './components/DebugConsole.jsx'
import './App.css'

const ROSLIB = window.ROSLIB

const DEFAULT_WS_URL = 'ws://localhost:9090'

export default function App() {
  const [connectionState, setConnectionState] = useState('disconnected')
  const [logs, setLogs] = useState([])
  const [showDebug, setShowDebug] = useState(true)
  const rosRef = useRef(null)
  const cmdVelRef = useRef(null)
  const manualOverrideRef = useRef(null)
  const reconnectTimer = useRef(null)

  const addLog = useCallback((message, type = 'info') => {
    const entry = {
      id: Date.now() + Math.random(),
      time: new Date().toLocaleTimeString('tr-TR'),
      message,
      type
    }
    setLogs(prev => [entry, ...prev].slice(0, 150))
  }, [])

  const connectRos = useCallback(() => {
    if (rosRef.current) {
      try { rosRef.current.close() } catch (e) { /* ignore */ }
    }

    setConnectionState('connecting')
    addLog('WebSocket bağlantısı kuruluyor...', 'info')

    const ros = new ROSLIB.Ros({ url: DEFAULT_WS_URL })
    rosRef.current = ros

    ros.on('connection', () => {
      setConnectionState('connected')
      addLog('Bağlantı başarılı!', 'success')
      if (reconnectTimer.current) {
        clearTimeout(reconnectTimer.current)
        reconnectTimer.current = null
      }

      // Setup /cmd_vel publisher
      cmdVelRef.current = new ROSLIB.Topic({
        ros: ros,
        name: '/cmd_vel',
        messageType: 'geometry_msgs/Twist'
      })

      // Setup /manual_override publisher — navigator'a WASD aktif sinyali
      manualOverrideRef.current = new ROSLIB.Topic({
        ros: ros,
        name: '/manual_override',
        messageType: 'std_msgs/Empty'
      })
    })

    ros.on('error', (error) => {
      setConnectionState('error')
      addLog('Bağlantı hatası!', 'error')
    })

    ros.on('close', () => {
      setConnectionState('disconnected')
      addLog('Bağlantı kapandı. 3 saniye sonra yeniden denenecek...', 'warning')
      cmdVelRef.current = null
      manualOverrideRef.current = null
      reconnectTimer.current = setTimeout(connectRos, 3000)
    })
  }, [addLog])

  useEffect(() => {
    connectRos()
    return () => {
      if (reconnectTimer.current) clearTimeout(reconnectTimer.current)
      if (rosRef.current) {
        try { rosRef.current.close() } catch (e) { /* ignore */ }
      }
    }
  }, [connectRos])

  const publishCmdVel = useCallback((linear, angular) => {
    if (!cmdVelRef.current) return
    const twist = new ROSLIB.Message({
      linear: { x: linear, y: 0.0, z: 0.0 },
      angular: { x: 0.0, y: 0.0, z: angular }
    })
    cmdVelRef.current.publish(twist)
    // WASD aktifken navigator'a sinyal gonder — cmd_vel catismasi onlenir
    if ((Math.abs(linear) > 0.01 || Math.abs(angular) > 0.01) && manualOverrideRef.current) {
      manualOverrideRef.current.publish(new ROSLIB.Message({}))
    }
  }, [])

  const move = useCallback((linear, angular) => {
    publishCmdVel(linear, angular)
    addLog(`KOMUT: İleri=${linear}, Dönüş=${angular}`, 'command')
  }, [publishCmdVel, addLog])

  const stopRobot = useCallback(() => {
    publishCmdVel(0.0, 0.0)
    addLog('KOMUT: Durduruldu.', 'command')
  }, [publishCmdVel, addLog])

  return (
    <div className="app-container">
      <Header
        connectionState={connectionState}
        showDebug={showDebug}
        onToggleDebug={() => setShowDebug(prev => !prev)}
      />

      <main className="main-content">
        <div className="dashboard-grid">
          {/* Left Column: Map */}
          <section className="map-section glass-card" id="map-section">
            <div className="section-header">
              <div className="section-icon">🗺️</div>
              <h2>SLAM Haritası</h2>
              <ConnectionStatus state={connectionState} />
            </div>
            <MapCanvas ros={rosRef.current} connectionState={connectionState} addLog={addLog} />
          </section>

          {/* Right Column: Controls */}
          <section className="controls-section glass-card" id="controls-section">
            <div className="section-header">
              <div className="section-icon">🎮</div>
              <h2>Sürüş Kontrolü</h2>
            </div>
            <ControlPad onMove={move} onStop={stopRobot} />
          </section>
        </div>

        {/* Debug Console (collapsible) */}
        {showDebug && (
          <section className="debug-section glass-card" id="debug-section">
            <DebugConsole logs={logs} onClose={() => setShowDebug(false)} />
          </section>
        )}
      </main>
    </div>
  )
}
