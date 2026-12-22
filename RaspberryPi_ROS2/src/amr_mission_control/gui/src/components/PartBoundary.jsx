import { Component } from "react";
import { Button } from "./ui";

/**
 * Contains a crash (bad data, no WebGL) in one part of the screen, so the top
 * bar and its E-stop stay up. The app-wide ErrorBoundary replaces everything.
 */
export default class PartBoundary extends Component {
  state = { error: null };
  static getDerivedStateFromError(error) { return { error }; }
  componentDidCatch(error, info) { console.error("[LEVERAGE]", error, info.componentStack); }
  render() {
    const { name, className = "panel", children } = this.props;
    if (!this.state.error) return children;
    return (
      <div className={className} role="alert">
        <h2 className="notice__title">{name} hit an error</h2>
        <p>{String(this.state.error)}</p>
        <p>The rest of the screen still works, the E-stop included. If trying again doesn’t help, reload the page.</p>
        <div className="notice__actions">
          <Button variant="secondary" onClick={() => this.setState({ error: null })}>Try again</Button>
        </div>
      </div>
    );
  }
}
