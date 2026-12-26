### Fixed

- **OnStep: the connect time sync no longer leaves the controller's clock hours off** (AlpacaCore, issue #4090). The driver sent `:SL#` and `:SC#` before `:SG#`. OnStepX reads `:SL#` and `:SC#` as local time and converts them with the timezone it has stored, and `:SG#` only stores a new timezone. A controller that kept a non-zero offset from an earlier session therefore got a UT that many hours wrong on the first connect (seen as a 5 h pointing error that the next connect cleared). The driver now sends `:SG#` first. The command formats and the error texts are unchanged.
