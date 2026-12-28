### Fixed

- **iOptron iEFW: a pulled wheel keeps one loss reason until the next Connect or Disconnect**, issue #4177. When a `Connected` read found the device node gone while a command was on the wire, the reason changed from "Serial link lost (device node gone)" to "iEFW serial link lost (errno 5)" as soon as that command failed. The first reason now stays, as on the iEAF focuser. The failed command still raises its own errno text.
