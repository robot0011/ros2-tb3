import { useEffect, useRef, useState } from 'react';

const GAZEBO_TOPIC = '/spectator/image_raw';

export default function GazeboPanel({ videoBase }) {
  const [nonce, setNonce] = useState(0);
  const [loaded, setLoaded] = useState(false);
  const [error, setError] = useState(false);
  const imgRef = useRef(null);

  const base = videoBase.replace(/\/$/, '');
  // Keep '/' literal: web_video_server matches the topic query without URL
  // decoding, so an encoded %2F would never find the stream.
  const streamUrl = `${base}/stream?topic=${GAZEBO_TOPIC}&type=mjpeg&width=1280&quality=82&_=${nonce}`;

  useEffect(() => {
    setLoaded(false);
    setError(false);
    const frameTimer = setTimeout(() => {
      const img = imgRef.current;
      if (img && img.naturalWidth > 0) setLoaded(true);
    }, 1500);
    const failTimer = setTimeout(() => {
      const img = imgRef.current;
      if (!img || img.naturalWidth === 0) {
        setError(true);
        setLoaded(false);
      }
    }, 5000);
    return () => {
      clearTimeout(frameTimer);
      clearTimeout(failTimer);
    };
  }, [streamUrl]);

  return (
    <section className="card gazebo-card">
      <div className="card-head">
        <div>
          <h2>Gazebo environment</h2>
          <p className="muted">
            Live spectator view of <code>tb3_world</code> from Gazebo Sim
          </p>
        </div>
        <span
          className={`chip ${
            error ? 'chip-err' : loaded ? 'chip-ok' : 'chip-wait'
          }`}
        >
          {error ? 'Unavailable' : loaded ? 'Live' : 'Connecting…'}
        </span>
      </div>

      <div className="gazebo-frame">
        <img
          ref={imgRef}
          key={streamUrl}
          src={streamUrl}
          alt="Live Gazebo view of the TurtleBot3 arena"
          onLoad={() => {
            setLoaded(true);
            setError(false);
          }}
          onError={() => {
            setError(true);
            setLoaded(false);
          }}
        />
        {!loaded && !error && (
          <div className="camera-overlay">
            <span>Waiting for Gazebo frames…</span>
          </div>
        )}
        {error && (
          <div className="camera-overlay camera-error">
            <strong>No Gazebo environment stream</strong>
            <span>
              The dashboard bridges <code>/spectator/image_raw</code> from
              Gazebo. Start the stack with <code>make web</code>, or restart{' '}
              <code>make web-bridge</code> while Gazebo is running.
            </span>
            <button
              type="button"
              className="btn btn-small"
              onClick={() => setNonce((value) => value + 1)}
            >
              Retry stream
            </button>
          </div>
        )}
      </div>
      <p className="hint camera-url">
        {base}/stream?topic={GAZEBO_TOPIC} · <code>spectator_camera</code>
      </p>
    </section>
  );
}
