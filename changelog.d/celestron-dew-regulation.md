### Added
- **Dew-point regulation for the Celestron dew heater** (Celestron Smart DewHeater Controller 2x switch): four opt-in switches (ids 16-19, a Regulate and a Dew Margin per heater; 20 switches in all, ids 0-15 unchanged) hold the heater ring a set margin above the dew point with a PI loop on Manual power, restore the captured Auto or Manual setting on Regulate off, a clean Disconnect, invalid inputs or destruction, and send nothing on a lost link; the controller's own Auto mode drew about 18 W at 73-75 % RH indoors (verified on hardware).

### Added (tests)
- **Dew-point regulation coverage** (Celestron dew heater): regulator settling, clamping, fallback and resume, disconnect and destruction fallback, lost-link silence, a Disconnect that sends only the regulating heater's fallback, a Power write sent at once while regulation is paused, a dew point above ambient pausing regulation, and the Regulate and Dew Margin switches in the concurrency stress and contract sweep.
