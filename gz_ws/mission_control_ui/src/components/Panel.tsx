import { PropsWithChildren } from "react";

interface PanelProps extends PropsWithChildren {
  title: string;
  subtitle?: string;
  rightAction?: string;
}

export function Panel({ title, subtitle, rightAction, children }: PanelProps) {
  return (
    <section className="panel">
      <header className="panel-header">
        <div>
          <h3>{title}</h3>
          {subtitle && <p>{subtitle}</p>}
        </div>
        {rightAction && <span className="panel-action">{rightAction}</span>}
      </header>
      {children}
    </section>
  );
}
