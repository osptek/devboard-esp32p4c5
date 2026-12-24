# Patched components

Copies of two Espressif components (Apache-2.0) with small local changes.
`main/idf_component.yml` points to them with `override_path`, so nothing needs
patching by hand. Each `.patch` file is the whole difference from the release
named here (tests and examples are left out of the copies).

| Component | Release | Why it is patched |
|---|---|---|
| [`esp_cam_sensor`](https://components.espressif.com/components/espressif/esp_cam_sensor) | 2.7.0 | Adds an SC2336 1080p mode at a real 15 fps (the 30 fps mode with a doubled frame length). The exposure can then reach 60 ms, which halves the gain, and so the noise, in low light. |
| [`usb_host_uvc`](https://components.espressif.com/components/espressif/usb_host_uvc) | 2.6.0 | Reports lost USB data to the application; keeps the frame after one the camera skipped; closing the stream of a camera that stopped answering fails instead of blocking for ever. |

To move to a newer release, download it, apply the patch in the component's
directory (`patch -p1 < ../<component>.patch`), and update the version in
`main/idf_component.yml`.
