# Third-party code used by beatSlicer

Three single-file audio decoders are bundled so the Beat Slicer can open FLAC, MP3 and Ogg Vorbis files without
any external library.  They are compiled once, in `src/decoders_impl.cpp`, and used only from `src/audio_file.cpp`.
WAV and AIFF are read by code of our own in `audio_file.cpp`.

| File | What it is | Version | Source | Licence |
|------|------------|---------|--------|---------|
| `dr_flac.h` | FLAC decoder (David Reid) | v0.13.5 (the header says "TBD": a post-0.13.4 snapshot of the `master` branch) | https://github.com/mackron/dr_libs | Public domain or MIT-0 (your choice) |
| `dr_mp3.h` | MP3 decoder (David Reid), built on minimp3 | v0.7.5 ("UNRELEASED": a post-0.7.4 snapshot of `master`) | https://github.com/mackron/dr_libs | Public domain or MIT-0 (your choice); minimp3 itself is CC0 |
| `stb_vorbis.c` | Ogg Vorbis decoder (Sean Barrett) | v1.25 | https://github.com/nothings/stb | Public domain or MIT (your choice) |

The full licence texts are at the end of each file.  All three licences allow use in a closed-source or a
commercial plugin without attribution; the notice is kept here anyway.

## How they are configured

`decoders_impl.cpp` defines, before including them:

* `DR_FLAC_NO_STDIO`, `DR_FLAC_NO_OGG`, `DR_MP3_NO_STDIO` - the plugin reads each file into memory itself (so that
  Windows paths with non-ASCII characters open correctly) and hands the decoders a memory buffer.
* `STB_VORBIS_NO_STDIO`, `STB_VORBIS_NO_INTEGER_CONVERSION`, `STB_VORBIS_NO_PUSHDATA_API` - the same, and float output only.

The files are not modified.  To update one, replace the file and run the decoder unit test
(`harness/test_audiofile.cpp`), which decodes a fixture of every supported format and compares it with the source.
