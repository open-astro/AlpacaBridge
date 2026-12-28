### Fixed

- **Allsky camera: one HTTP 404 from the image URL no longer fails a Connect** (issue #3819). A camera's server can answer one 404 between two good frames; the poll already tolerated it, but the Connect's HEAD failed on it. Connect now asks once more after 2 s and fails only when the second answer is also a 404, with the same message as before. A Disconnect during that wait ends the Connect within 50 ms.
