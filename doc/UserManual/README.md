# User manuals

| Device | English | Deutsch |
|---|---|---|
| FLipMouse | [User manual](FLipMouseUserManual.md) ([PDF](FLipMouseUserManual.pdf)) | [Anwendungsanleitung](FLipMouseAnwendungsanleitung.md) ([PDF](FLipMouseAnwendungsanleitung.pdf)) |
| FABI | [User manual](FabiUserManual.md) ([PDF](FabiUserManual.pdf)) | [Anwendungsanleitung](FabiAnwendungsanleitung.md) ([PDF](FabiAnwendungsanleitung.pdf)) |

The manuals describe firmware version 4. The manuals of former versions are available in the repositories of [FLipMouse](https://github.com/asterics/FLipMouse/tree/master/Documentation/UserManual) and [FABI](https://github.com/asterics/FABI/tree/master/Documentation/UserManual).

## Updating the manuals

1. **Text:** edit the markdown files. Many chapters are the same for both devices, so please change all four files. Table of contents and figure numbers are updated automatically by the script of step 3.
2. **Screenshots:** after changes of the web GUI, `node scripts/manual_screenshots.mjs` takes all screenshots again, with simulated devices. A filter limits them, e.g. `node scripts/manual_screenshots.mjs fm/en`.
3. **PDF files:** `python3 scripts/create_manuals.py` creates the PDF files and reports wrong links and missing images.

What the scripts need is described at the beginning of each file.
