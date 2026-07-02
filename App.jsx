import { useState } from "react";
import { ThemeProvider, useTheme } from "./context/ThemeProvider";
import { SystemProvider, useSystem } from "./context/SystemContext";
import { LanguageProvider } from "./context/LanguageContext";
import { SettingsProvider } from "./context/SettingsContext";
import Login from "./components/ui/login-1";
import Sidebar from "./components/Sidebar";
import TopHeader from "./components/TopHeader";
import Footer from "./components/Footer";
import OverviewView from "./views/OverviewView";
import RemoteControlView from "./views/RemoteControlView";
import SafetyCenterView from "./views/SafetyCenterView";
import SettingsView from "./views/SettingsView";

/**
 * Maps sidebar navigation to system modes.
 */
const VIEW_MODE_MAP = {
  overview: "Auto",
  remote: "Manual",
  safety: "Safe Mode",
};

function Dashboard({ onLogout }) {
  const [activeView, setActiveView] = useState("overview");
  const { changeMode } = useSystem();
  const { setDark } = useTheme();

  const handleNavigate = (view) => {
    setActiveView(view);
    // Sync system mode when switching views
    if (VIEW_MODE_MAP[view]) {
      changeMode(VIEW_MODE_MAP[view]);
    }
  };

  const handleLogout = () => {
    setDark(); // Reset to dark on logout
    onLogout();
  };

  const renderView = () => {
    switch (activeView) {
      case "overview":
        return <OverviewView />;
      case "remote":
        return <RemoteControlView />;
      case "safety":
        return <SafetyCenterView />;
      case "settings":
        return <SettingsView />;
      default:
        return <OverviewView />;
    }
  };

  return (
    <div className="h-screen w-full flex overflow-hidden">
      {/* Sidebar */}
      <Sidebar
        activeView={activeView}
        onNavigate={handleNavigate}
        onLogout={handleLogout}
      />

      {/* Main Content Area */}
      <main className="flex-1 flex flex-col overflow-y-auto px-4 sm:px-6 lg:px-8">
        <TopHeader />
        <div className="flex-1 pb-4">{renderView()}</div>
        <Footer />
      </main>
    </div>
  );
}

export default function App() {
  const [isAuthenticated, setIsAuthenticated] = useState(false);

  return (
    <ThemeProvider>
      <LanguageProvider>
        <SettingsProvider>
          {!isAuthenticated ? (
            <Login onLogin={() => setIsAuthenticated(true)} />
          ) : (
            <SystemProvider>
              <Dashboard onLogout={() => setIsAuthenticated(false)} />
            </SystemProvider>
          )}
        </SettingsProvider>
      </LanguageProvider>
    </ThemeProvider>
  );
}
