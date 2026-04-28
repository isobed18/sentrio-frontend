import { useEffect, useRef, useState } from 'react'
import './MapCanvas.css'

const ROSLIB = window.ROSLIB

export default function MapCanvas({ ros, connectionState, addLog }) {
  const canvasRef = useRef(null)
  const containerRef = useRef(null)
  const listenerRef = useRef(null)
  const [mapInfo, setMapInfo] = useState(null)

  useEffect(() => {
    if (!ros || connectionState !== 'connected') {
      // Cleanup old listener
      if (listenerRef.current) {
        try { listenerRef.current.unsubscribe() } catch (e) { /* ignore */ }
        listenerRef.current = null
      }
      return
    }

    const canvas = canvasRef.current
    if (!canvas) return
    const ctx = canvas.getContext('2d')

    const mapListener = new ROSLIB.Topic({
      ros: ros,
      name: '/map',
      messageType: 'nav_msgs/OccupancyGrid'
    })
    listenerRef.current = mapListener

    mapListener.subscribe((message) => {
      const width = message.info.width
      const height = message.info.height
      const data = message.data
      const resolution = message.info.resolution

      if (canvas.width !== width || canvas.height !== height) {
        canvas.width = width
        canvas.height = height
      }

      setMapInfo({
        width,
        height,
        resolution: resolution.toFixed(3),
        timestamp: new Date().toLocaleTimeString('tr-TR')
      })

      const imgData = ctx.createImageData(width, height)
      const isBase64 = typeof data === 'string'
      const decodedData = isBase64 ? atob(data) : data

      for (let row = 0; row < height; row++) {
        for (let col = 0; col < width; col++) {
          const mapIndex = col + (height - row - 1) * width
          let val = isBase64 ? decodedData.charCodeAt(mapIndex) : data[mapIndex]
          if (isBase64 && val > 127) val -= 256

          let r, g, b
          if (val === -1) {
            // Bilinmeyen – koyu gri-mavi
            r = 25; g = 30; b = 48
          } else if (val === 100) {
            // Engel – parlak cyan-beyaz
            r = 0; g = 235; b = 200
          } else if (val === 0) {
            // Boş alan – koyu lacivert
            r = 16; g = 22; b = 40
          } else {
            // Ara değerler
            const t = val / 100.0
            r = Math.floor(16 + t * (0 - 16) + t * 235)
            g = Math.floor(22 + t * (235 - 22))
            b = Math.floor(40 + t * (200 - 40))
          }

          const pixelIndex = (row * width + col) * 4
          imgData.data[pixelIndex] = r
          imgData.data[pixelIndex + 1] = g
          imgData.data[pixelIndex + 2] = b
          imgData.data[pixelIndex + 3] = 255
        }
      }
      ctx.putImageData(imgData, 0, 0)
    })

    addLog('/map topic\'ine abone olundu.', 'info')

    return () => {
      if (listenerRef.current) {
        try { listenerRef.current.unsubscribe() } catch (e) { /* ignore */ }
        listenerRef.current = null
      }
    }
  }, [ros, connectionState, addLog])

  return (
    <div className="map-wrapper" ref={containerRef}>
      <div className="map-canvas-container">
        <canvas
          ref={canvasRef}
          id="map-canvas"
          width={200}
          height={200}
          className="map-canvas"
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
