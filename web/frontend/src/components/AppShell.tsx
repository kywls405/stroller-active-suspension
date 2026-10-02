"use client";

import Link from "next/link";
import { usePathname } from "next/navigation";
import type { ReactNode } from "react";

const NAVIGATION = [
  { href: "/", label: "실시간", glyph: "⌁" },
  { href: "/sessions", label: "기록 세션", glyph: "▤" },
  { href: "/settings", label: "설정", glyph: "◉" },
];

export function AppShell({ children }: { children: ReactNode }) {
  const pathname = usePathname();
  return (
    <div className="app-shell">
      <aside className="sidebar">
        <Link href="/" className="brand" aria-label="RideLab 홈">
          <span className="brand-mark"><i /><i /><i /></span>
          <span><strong>RideLab</strong><small>ACTIVE SUSPENSION</small></span>
        </Link>
        <nav aria-label="주요 메뉴">
          {NAVIGATION.map((item) => {
            const active = item.href === "/" ? pathname === "/" : pathname.startsWith(item.href);
            return <Link key={item.href} href={item.href} className={active ? "active" : ""}><span>{item.glyph}</span>{item.label}</Link>;
          })}
        </nav>
        <div className="safety-note">
          <span className="safety-icon">↗</span>
          <div><strong>FAIL-SAFE CONTROL</strong><p>OFF 또는 통신 단절 시 모터는 COAST 상태입니다.</p></div>
        </div>
      </aside>
      <main className="main-content">{children}</main>
    </div>
  );
}
