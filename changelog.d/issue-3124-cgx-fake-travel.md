### Fixed (tests)

- The Celestron CGX USB and SkyPortal TCP fakes now follow their commanded motor counts on either side of the pole. Simulated slews from home previously moved the RA encoder away from its target and tripped the driver's wrong-way guard (#3124).
