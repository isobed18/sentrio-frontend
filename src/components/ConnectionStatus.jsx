import './ConnectionStatus.css'

export default function ConnectionStatus({ state }) {
  const colors = {
    connected: 'var(--accent-success)',
    connecting: 'var(--accent-warning)',
    disconnected: 'var(--text-muted)',
    error: 'var(--accent-danger)'
  }

  return (
    <div
      className={`conn-indicator ${state}`}
      style={{ '--indicator-color': colors[state] }}
      title={`WebSocket: ${state}`}
    >
      <span className="conn-dot"></span>
    </div>
  )
}
