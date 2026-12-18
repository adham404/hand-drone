import type { Metadata, Viewport } from "next";
import "./globals.css";

export const metadata: Metadata = {
  title: "Hand-Drone simulator",
  description: "Fly a drone with your hand: the browser simulation of the open-source Hand-Drone project.",
};

export const viewport: Viewport = { width: "device-width", initialScale: 1, themeColor: "#11141a" };

export default function RootLayout({ children }: { children: React.ReactNode }) {
  return (
    <html lang="en">
      <body>{children}</body>
    </html>
  );
}
