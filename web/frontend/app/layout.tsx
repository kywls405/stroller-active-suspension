import type { Metadata } from "next";
import "./globals.css";

export const metadata: Metadata = {
  metadataBase: new URL("http://localhost:3000"),
  title: "RideLab | 유모차 능동 서스펜션 모니터",
  description: "차체·좌석 IMU와 네 개 모터 상태를 실시간으로 확인하고 기록하는 로컬 대시보드",
  icons: { icon: "/favicon.svg", shortcut: "/favicon.svg" },
  openGraph: {
    title: "RideLab | 유모차 능동 서스펜션 모니터",
    description: "차체·좌석 진동과 네 개 모터를 실시간으로 기록하고 분석합니다.",
    type: "website",
    images: [{ url: "/og.png", width: 1744, height: 904, alt: "RideLab 유모차 능동 서스펜션 모니터" }],
  },
  twitter: {
    card: "summary_large_image",
    title: "RideLab | 유모차 능동 서스펜션 모니터",
    description: "LIVE TELEMETRY · RECORD · ANALYZE",
    images: ["/og.png"],
  },
};

export default function RootLayout({ children }: Readonly<{ children: React.ReactNode }>) {
  return <html lang="ko"><body>{children}</body></html>;
}
