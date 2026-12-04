# Public build

`build.sh` turns the saved choreography into a static site in `dist/` that needs no runtime,
bridge, or server code: upload the folder as is (GitHub Pages, Netlify, Cloudflare Pages).

```bash
make demo                     # one runtime only, in another terminal
./viewer/publish/build.sh     # records the motion from the runtime, then assembles dist/
./viewer/publish/build.sh --reuse-motion   # rebuild without re-recording
```

`record.py` deploys `viewer/choreography/rickroll_10s_aloha.json` as an FSM, plays it twice in
real time, and keeps the second pass of `/xform_world` so the loop wraps smoothly. The public page
replays those runtime-computed link poses in sync with the song, looping.

## What the public page can and cannot do

- Static files only: no WebSocket, no form, no POST, no query parameters, no user input beyond
  orbiting the camera and turning the sound on.
- Every request stays on the page's own origin. three.js 0.160.0 is vendored from the npm tarball,
  pinned by SHA-512, instead of loaded from a CDN.
- A Content-Security-Policy meta tag allows only same-origin scripts plus the import map by hash,
  with `default-src 'none'`, `base-uri 'none'`, `form-action 'none'`, and `object-src 'none'`.
- `_headers` repeats the CSP and adds `nosniff`, `no-referrer`, a restrictive Permissions-Policy,
  and COOP for hosts that read it (Netlify, Cloudflare Pages). GitHub Pages ignores it.
- The song is copied with its metadata stripped, and the build fails if `dist/` mentions a local
  address or path.

Never expose `make demo` (port 9095) or the viewer bridge (8088/8089) to the internet: they let
any client set parameters, deploy FSMs, and write files. Both bind to 127.0.0.1 only.

Browsers block autoplay with sound, so the page starts muted and turns the sound on at the first
click, tap, or key press, or with the "Turn sound on" button.
