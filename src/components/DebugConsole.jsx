import { useRef, useEffect } from 'react'
import './DebugConsole.css'

export default function DebugConsole({ logs, onClose }) {
  const scrollRef = useRef(null)

  useEffect(() => {
    if (scrollRef.current) {
      scrollRef.current.scrollTop = 0
    }
  }, [logs])

  const typeColors = {
    info: 'var(--accent-primary)',
    success: 'var(--accent-success)',
    warning: 'var(--accent-warning)',
    error: 'var(--accent-danger)',
    command: 'var(--accent-secondary)'
  }

  const typeIcons = {
    info: 'ℹ',
    success: '✓',
    warning: '⚠',
    error: '✕',
    command: '▶'
  }

  return (
    <div className="debug-console" id="debug-console">
      <div className="debug-header">
        <div className="debug-title">
          <span className="debug-dot"></span>
          <span className="debug-dot"></span>
          <span className="debug-dot"></span>
          <span className="debug-title-text mono">Sistem Konsolu</span>
        </div>
        <button className="debug-close" onClick={onClose} title="Konsolu Kapat" id="close-debug-btn">
          <svg viewBox="0 0 20 20" fill="currentColor" width="14" height="14">
            <path fillRule="evenodd" d="M4.293 4.293a1 1 0 011.414 0L10 8.586l4.293-4.293a1 1 0 111.414 1.414L11.414 10l4.293 4.293a1 1 0 01-1.414 1.414L10 11.414l-4.293 4.293a1 1 0 01-1.414-1.414L8.586 10 4.293 5.707a1 1 0 010-1.414z" clipRule="evenodd"/>
          </svg>
        </button>
      </div>
      <div className="debug-body mono" ref={scrollRef}>
        {logs.length === 0 ? (
          <div className="debug-empty">Henüz log yok...</div>
        ) : (
          logs.map((log) => (
            <div
              key={log.id}
              className="debug-line"
              style={{ '--log-color': typeColors[log.type] }}
            >
              <span className="debug-time">{log.time}</span>
              <span className="debug-icon">{typeIcons[log.type]}</span>
              <span className="debug-msg">{log.message}</span>
            </div>
          ))
        )}
      </div>
    </div>
  )
}
