import { useCallback } from 'react'
import './ControlPad.css'

export default function ControlPad({ onMove, onStop }) {
  const handlePress = useCallback((linear, angular) => {
    onMove(linear, angular)
  }, [onMove])

  const handleRelease = useCallback(() => {
    onStop()
  }, [onStop])

  // Prevent default touch behavior to avoid scroll
  const touchProps = (linear, angular) => ({
    onMouseDown: () => handlePress(linear, angular),
    onMouseUp: handleRelease,
    onMouseLeave: handleRelease,
    onTouchStart: (e) => { e.preventDefault(); handlePress(linear, angular) },
    onTouchEnd: (e) => { e.preventDefault(); handleRelease() },
    onTouchCancel: handleRelease
  })

  return (
    <div className="control-pad" id="control-pad">
      <div className="dpad-grid">
        {/* İleri (W) */}
        <button
          className="dpad-btn dpad-up"
          {...touchProps(0.5, 0.0)}
          id="btn-forward"
          aria-label="İleri"
        >
          <svg viewBox="0 0 24 24" fill="currentColor" width="24" height="24">
            <path d="M12 4l-8 8h5v8h6v-8h5z"/>
          </svg>
          <span className="dpad-label">W</span>
        </button>

        {/* Sol (A) */}
        <button
          className="dpad-btn dpad-left"
          {...touchProps(0.0, 1.5)}
          id="btn-left"
          aria-label="Sol"
        >
          <svg viewBox="0 0 24 24" fill="currentColor" width="24" height="24">
            <path d="M4 12l8-8v5h8v6h-8v5z"/>
          </svg>
          <span className="dpad-label">A</span>
        </button>

        {/* Dur (S) */}
        <button
          className="dpad-btn dpad-stop"
          onClick={onStop}
          id="btn-stop"
          aria-label="Dur"
        >
          <svg viewBox="0 0 24 24" fill="currentColor" width="20" height="20">
            <rect x="6" y="6" width="12" height="12" rx="2"/>
          </svg>
          <span className="dpad-label">S</span>
        </button>

        {/* Sağ (D) */}
        <button
          className="dpad-btn dpad-right"
          {...touchProps(0.0, -1.5)}
          id="btn-right"
          aria-label="Sağ"
        >
          <svg viewBox="0 0 24 24" fill="currentColor" width="24" height="24">
            <path d="M20 12l-8-8v5H4v6h8v5z"/>
          </svg>
          <span className="dpad-label">D</span>
        </button>

        {/* Geri (X) */}
        <button
          className="dpad-btn dpad-down"
          {...touchProps(-0.5, 0.0)}
          id="btn-backward"
          aria-label="Geri"
        >
          <svg viewBox="0 0 24 24" fill="currentColor" width="24" height="24">
            <path d="M12 20l8-8h-5V4H9v8H4z"/>
          </svg>
          <span className="dpad-label">X</span>
        </button>
      </div>

      <div className="speed-info mono">
        <span>Linear: 0.5 m/s</span>
        <span className="speed-sep">|</span>
        <span>Angular: 1.5 rad/s</span>
      </div>
    </div>
  )
}
