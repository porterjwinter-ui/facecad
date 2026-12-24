# Plugins

A plugin is a program that changes the design. It lives in a folder with a
`plugin.json` manifest and appears in the **Plugins** menu on the right of the
toolbar. Choosing it shows a form built from the manifest, runs the program on
the design, and reads the result back as one step that **Undo** reverses.

## Where plugins live

- `~/.local/share/facecad/plugins/<folder>/plugin.json`
- any folder listed in `$FACECAD_PLUGINS` (colon-separated), looked at first

The menu reads the folders each time it opens, so a plugin added while the app
runs is there without a restart. **Plugins ▸ Open Plugins Folder** opens the
first folder. A manifest that cannot be read is listed in the menu as
"Not loaded", with the reason.

A symlink works: `ln -s ~/code/my-plugin ~/.local/share/facecad/plugins/my-plugin`.

## The manifest

```json
{
  "id": "guitar-body",
  "name": "Guitar Body",
  "description": "Shown at the top of the form and as the menu tooltip.",
  "command": ["python3", "guitar_body.py"],
  "args": [
    {"name": "body", "label": "Body", "type": "choice", "default": "strat",
     "choices": [{"value": "strat", "label": "Strat-style"}, "tele"]},
    {"name": "lefty", "label": "Left-handed", "type": "bool", "default": false},
    {"name": "scale_len", "label": "Scale length", "type": "length",
     "default": 648, "min": 500, "max": 800, "step": 0.5, "decimals": 2,
     "tip": "Tooltip for the field"},
    {"name": "count", "type": "number", "default": 3},
    {"name": "title", "type": "text", "default": ""}
  ]
}
```

| type | field | value passed |
|---|---|---|
| `choice` | drop-down; a choice is a string or `{value, label}` | the value string |
| `bool` | check box | `true` / `false` |
| `number` | spin box (`min`, `max`, `step`, `decimals`) | number |
| `length` | spin box in **millimetres**, whatever the design's units | number (mm) |
| `text` | line edit | string |

## The contract

The command runs **in the plugin's folder** as

    <command...> --document DESIGN.fcad --args VALUES.json

- `DESIGN.fcad` is the current design in the normal file format (see
  `src/kernel/Serialize.cpp`). The plugin edits it **in place**.
- `VALUES.json` is an object of `name: value` from the form.
- Exit status `0` is success: the file is read back and replaces the design as
  one undoable step. Anything else leaves the design untouched and shows the
  end of stderr.
- Lines on stdout starting `NOTE:` are shown to the user afterwards.
- The values chosen are kept in the design (prop `plugin:<id>`), so the form
  opens with them next time. A kept value the manifest no longer allows falls
  back to its default.
- A run is stopped after two minutes.

The plugin does not run while a sketch or a command is open.

### Writing one that can be run again

A plugin that adds geometry should **update its own features in place**
rather than add new ones each run, so that what the user built on them keeps
its references:

- Mark the features it owns, e.g. `"props": {"plugin": "<id>", "role": "pickups"}`,
  and on the next run find them by that mark and keep their `id`.
- Keep sketch entity ids stable: give every entity a `name` and reuse the id
  the previous run gave that name. Write entities in ascending id order.
- Leave features and parameters it does not own alone.
- Sizes can be bound to **user parameters** (top-level `"parameters"`) through
  constraint `"expression"`s, so the Parameters dialog edits them live. Keep the
  constraint count modest in a big sketch, though: a sketch's constraints are
  checked as one system, and that cost grows much faster than the sketch (about
  15 ms for 74 constraints, 2 s for 592). Plain geometry, updated by running the
  plugin again, stays quick at any size.

`facecad-plugin/guitar-body` in the MidTar project is a complete example.

## Code

- `src/app/Plugins.hpp/.cpp`: discovery, manifests, running (Qt Core only;
  tested by `tests/test_plugins.cpp`).
- `src/app/PluginDialog.hpp/.cpp`: the form.
- `MainWindow::rebuildPluginMenu`, `MainWindow::runPlugin`: the menu and the
  one-step replace.
