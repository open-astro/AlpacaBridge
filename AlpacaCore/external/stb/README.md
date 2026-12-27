# stb (vendored)

Two single-file libraries from [nothings/stb](https://github.com/nothings/stb), public domain or MIT at your choice
([LICENSE](LICENSE), the text at the end of each file):

| File | Version | Upstream commit | sha256 |
| --- | --- | --- | --- |
| `stb_image.h` | v2.34 | [`1da9ade1e66195252114f5da497f244704a6c58d`](https://github.com/nothings/stb/blob/1da9ade1e66195252114f5da497f244704a6c58d/stb_image.h) | `dfc2aadda6295f67f677587773f25e5bf8c8ad427ed0db7c518525c91e72e020` |
| `stb_image_write.h` | v1.19 | [`6b5799bae8a1fe3792691ef4b72ae26434c3e799`](https://github.com/nothings/stb/blob/6b5799bae8a1fe3792691ef4b72ae26434c3e799/stb_image_write.h) | `5d89edc8bffd848f3e138b2a1dbec67aadbed591894bde16ade7c83dc233af9b` |

Both files are byte-for-byte the upstream files at those commits.

- `stb_image.h`: the `allsky` vendor decodes the camera's JPEG with it (issue #3761). It is compiled into
  `AlpacaCore/src/vendors/allsky/allsky_image_analysis.cpp` only, with `STBI_ONLY_JPEG` (no other format is compiled)
  and `STB_IMAGE_STATIC` (no decoder symbol is exported). The process can already hold libjpeg builds of two ABI
  versions, and a call into the system libjpeg failed with "Wrong JPEG library version: library is 90, caller
  expects 62". The driver checks a frame's pixel size from its header before decoding (`kAllskyMaxPixels`).
  `AlpacaCore/src/vendors/allsky/CMakeLists.txt` stops the build when the file's sha256 is not the one above.
- `stb_image_write.h`: the allsky tests only, to encode synthetic star fields. It is in no shipped binary.

To update: take both files from one upstream commit, check them against that commit, then update this table and
`ALLSKY_STB_IMAGE_SHA256` in `AlpacaCore/src/vendors/allsky/CMakeLists.txt` together.
