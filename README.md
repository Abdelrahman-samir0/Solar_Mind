🌞 Solar Mind

Solar Mind is an intelligent solar panel management system designed to maximize solar energy generation while minimizing maintenance requirements. The system combines hybrid solar tracking, smart self-cleaning, passive cooling, and IoT-based monitoring and control into one autonomous solution.

📌 Project Overview
Solar Mind improves photovoltaic (PV) system performance by integrating several smart technologies into a single platform.
The system continuously optimizes the panel orientation using hybrid tracking algorithms, automatically cleans the panel when necessary, reduces panel temperature using passive cooling, and allows users to monitor and control the entire system remotely through a web dashboard.

🚀 Features
  1. Hybrid Solar Tracking
    Dual-axis solar tracking
    Hybrid tracking algorithm
    Automatic sun positioning
    High tracking accuracy
    East positioning before sunrise
  3. Smart Self-Cleaning
    Automatic cleaning only when needed
    Reduces dust accumulation
    Saves water and energy
    Improves panel efficiency
  4. Smart Passive Cooling
    Passive cooling mechanism
    Lowers panel temperature
    Improves electrical efficiency
    Requires no additional power
  5. Day / Night Mode
    Automatic day detection
    Night parking mode
    East orientation before sunrise
    Fully automatic switching
  6. Safe Mode
    Wind protection mode
    Horizontal panel position during high wind
    Limit switch protection
    Audible buzzer indication
    Manual exit through dashboard
  7. Web Dashboard Monitoring & Manual Control
    Real-time monitoring
    Remote control
    Live sensor readings
    Manual movement control
    Cleaning control
    Safe Mode activation
    System status monitoring

⚙ Hardware Components
  Arduino Mega 2560
  ESP8266 Wi-Fi Module
  NEMA Stepper Motors
  DM860 Stepper Driver
  HMC5883L Digital Compass
  LDR Sensors
  Wind Speed Sensor (Anemometer)
  Temperature Sensor
  Limit Switches
  Linear Actuator
  Water Pump
  Cleaning Brush
  Solar Panel
  Passive Cooling System
  Power Supply

💻 Software
  Arduino IDE
  Embedded C
  ESP8266 Firmware
  HTML
  CSS
  JavaScript
  IoT Web Dashboard

🌐 Dashboard Functions
  
  The web dashboard provides complete remote monitoring and manual control.
  
  Monitoring
  Panel Temperature
  Wind Speed
  Tracking Angle
  System Status
  Cleaning Status
  Day/Night Status
  Safe Mode Status
  Manual Control
  Move Up
  Move Down
  Rotate Left
  Rotate Right
  Start Cleaning
  Stop Cleaning
  Enable Safe Mode
  Disable Safe Mode
  
🔄 System Workflow
                    Start
                    
                    ↓
                    
                    Initialize System
                    
                    ↓
                    
                    Check Day / Night
                    
                    ├── Night
                    │      ↓
                    │  East Position
                    │
                    └── Day
                           ↓
                    Read Sensors
                           ↓
                    Hybrid Tracking
                           ↓
                    Check Temperature
                           ↓
                    Passive Cooling
                           ↓
                    Check Dust
                           ↓
                    Cleaning if Needed
                           ↓
                    Check Wind Speed
                           ↓
                    Safe Mode (if necessary)
                           ↓
                    Update Dashboard
                           ↓
                    Repeat

📈 Advantages
  Higher energy generation
  Reduced maintenance cost
  Automatic cleaning
  Improved panel lifespan
  Lower operating temperature
  Remote monitoring
  Fully autonomous operation
  Cost-effective solution

🎯 Applications
  Residential solar systems
  Commercial PV installations
  Solar farms
  Remote monitoring stations
  Smart energy systems
  Research and educational projects

📷 Project Demonstration
  
  Hybrid dual-axis tracking
  Automatic self-cleaning
  Passive cooling
  Day/Night automatic operation
  Safe Mode during high wind
  IoT dashboard monitoring
  Manual remote control
