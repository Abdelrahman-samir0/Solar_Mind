Solar Mind

Smart Solar Tracking & Cleaning System

Overview:
  Solar Mind is an intelligent solar energy system designed to maximize photovoltaic (PV) efficiency through dual-axis solar tracking and a smart self-cleaning mechanism.
  
The system automatically follows the sun throughout the day and activates cleaning only when a drop in power output is detected.

Objectives:
  Maximize solar energy harvesting
  Reduce efficiency loss due to dust accumulation
  Minimize water and energy consumption
  Provide a fully automated and reliable system

System Features:
   Dual-axis solar tracking (horizontal & vertical)
   LDR-based light sensing for sun positioning
   Real-time power monitoring (Voltage & Current)
   Smart cleaning based on power degradation
   Automated wiper cleaning mechanism
   Safety system using limit switches
   Manual control via remote controller
   
system Architecture: 
  1. Mechanical System
    Dual-axis moving structure
    Linear actuator for tilt control
    Wiper-based cleaning mechanism
  2. Electrical System
    Arduino Mega (main controller)
    LDR sensors (sun tracking)
    Voltage & current sensors
    Motor drivers and actuators
  3. Control System
    Closed-loop tracking algorithm
    Power calculation (V × I)
    Decision-making for cleaning activation

Hardware Components:
  Arduino Mega 2560
  NEMA 34 Stepper Motor (tracking)
  NEMA 17 Motor (cleaning system)
  Linear Actuator (tilt control)
  ACS712 Current Sensor
  Voltage Sensor (0–25V)
  LDR Sensors
  Motor Drivers (DM860, DRV8825, BTS7960)
  Water Pump
Working Principle:
  Tracking Phase
  LDR sensors detect sunlight direction
  Motors adjust panel position to face the sun
  Monitoring Phase
  Voltage and current are measured
  Output power is calculated
  Cleaning Decision
  If power drops below a threshold → cleaning is triggered
  Cleaning Phase
  Water pump + wiper system removes dust
  System resumes tracking after cleaning
Operating Modes:
  Automatic Mode (Tracking + Monitoring + Cleaning)
  Manual Mode (Remote control operation)
  Safety Mode (Limit protection & stop)
Advantages:
  Increased energy efficiency (up to ~30–45% vs fixed systems)
  Reduced manual maintenance
  Optimized water usage
  Cost-effective implementation
Future Improvements:
  IoT integration for remote monitoring
  AI-based prediction for cleaning timing
  Data logging and performance analytics
  Weather-based adaptive control

📚 References
IEEE papers on solar tracking systems
PV system performance studies
Embedded systems and control design resources
