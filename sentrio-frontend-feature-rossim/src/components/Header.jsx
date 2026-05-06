import './Header.css'

export default function Header({ connectionState, showDebug, onToggleDebug }) {
  const statusColors = {
    connected: 'var(--accent-success)',
    connecting: 'var(--accent-warning)',
    disconnected: 'var(--text-muted)',
    error: 'var(--accent-danger)'
  }

  const statusLabels = {
    connected: 'Bağlı',
    connecting: 'Bağlanıyor...',
    disconnected: 'Bağlantı Yok',
    error: 'Hata'
  }

  return (
    <header className="app-header" id="app-header">
      <div className="header-inner">
        <div className="header-brand">
          <div className="brand-icon">
            <svg viewBox="0 0 32 32" fill="none" xmlns="http://www.w3.org/2000/svg">
              <circle cx="16" cy="16" r="14" stroke="var(--accent-primary)" strokeWidth="2" opacity="0.3"/>
              <circle cx="16" cy="16" r="8" stroke="var(--accent-primary)" strokeWidth="2"/>
              <circle cx="16" cy="16" r="3" fill="var(--accent-primary)"/>
              <line x1="16" y1="2" x2="16" y2="8" stroke="var(--accent-primary)" strokeWidth="1.5"/>
              <line x1="16" y1="24" x2="16" y2="30" stroke="var(--accent-primary)" strokeWidth="1.5"/>
              <line x1="2" y1="16" x2="8" y2="16" stroke="var(--accent-primary)" strokeWidth="1.5"/>
              <line x1="24" y1="16" x2="30" y2="16" stroke="var(--accent-primary)" strokeWidth="1.5"/>
            </svg>
          </div>
          <div className="brand-text">
            <h1>Sentrio</h1>
            <span className="brand-subtitle">Komuta Merkezi</span>
          </div>
        </div>

        <div className="header-actions">
          <div className="status-badge" style={{ '--status-color': statusColors[connectionState] }}>
            <span className={`status-dot ${connectionState === 'connected' ? 'active' : ''} ${connectionState === 'error' ? 'error' : ''}`}></span>
            <span className="status-text">{statusLabels[connectionState]}</span>
          </div>

          <button
            className={`header-btn ${showDebug ? 'active' : ''}`}
            onClick={onToggleDebug}
            title={showDebug ? 'Konsolu Gizle' : 'Konsolu Göster'}
            id="toggle-debug-btn"
          >
            <svg viewBox="0 0 20 20" fill="currentColor" width="18" height="18">
              <path d="M3 4a1 1 0 011-1h12a1 1 0 110 2H4a1 1 0 01-1-1zm0 4a1 1 0 011-1h12a1 1 0 110 2H4a1 1 0 01-1-1zm0 4a1 1 0 011-1h8a1 1 0 110 2H4a1 1 0 01-1-1z"/>
            </svg>
          </button>
        </div>
      </div>
    </header>
  )
}
