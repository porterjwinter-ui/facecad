# The AI column

`Ctrl+I`, or **AI** on the top strip. It works on the design that is open, and
every change it makes is a normal timeline step that Undo takes back.

## Connections

The name at the top of the column switches between them; **Connections** sets
them up.

| Connection | What it needs | Pictures | Video |
|---|---|---|---|
| Claude | Claude Code, installed and signed in | yes | as pictures |
| Codex | Codex or the ChatGPT app, signed in | yes | as pictures |
| opencode, Gemini CLI, Copilot, Qwen Code | the program, signed in | if it takes them | as pictures |
| Other agent | any program that speaks ACP | if it takes them | as pictures |
| Claude API | a key | yes | as pictures |
| OpenAI API | a key | yes | yes, with GPT-6.3 Astra |
| Gemini API | a key | yes | yes |
| Other API | an address that answers like OpenAI's chat API (Ollama, LM Studio, OpenRouter) | if the model takes them | as pictures |

A subscription is always used through its own program. facecad starts the
program its owner installed and never asks for, sees or keeps the sign-in.
Anthropic and OpenAI both keep sign-in to their own programs, so this is the
supported way to use a plan and not a shortcut round it.

Keys are kept in `ai.json` beside the preferences, readable only by their owner.
`ANTHROPIC_API_KEY`, `OPENAI_API_KEY` and `GEMINI_API_KEY` are used when no key
has been typed, and are then not written down.

Video files need `ffmpeg`.

## What it can do

**The design.** The tools are in `src/app/ai/Tools.cpp`. `run_command` runs any
command of the registry through the command panel, so a new command needs
nothing here. `insert` brings in a file: an SVG or DXF as a sketch at a real
width, a picture as a reference to trace, a STEP or STL as a body.

**Everything else.** A program (Claude, Codex, opencode ...) runs as it does in
a terminal, in the folder of the design, or in one kept for it while the
design has none. It has its own tools, settings, instructions and connections:
the web, Python, files, a shell. A model behind an API has none of that, so it is
given a shell and, where the service does not search the web itself, a way to
read a page (`Outside.cpp`). OpenAI, Claude and Gemini search with their own.

**Asking first.** Each connection has a Commands setting. "Run automatically" is
the default for programs: Claude Code's auto mode, and Codex's own rule of asking
before it leaves the folder. What they are unsure of is asked in the column. The
default for an API is "Ask first", because nothing but the person judges what a
bare model wants to run. "Always allow" lasts for the conversation.

## The design's folder

A saved design is a folder:

    guitar.facecad/
      guitar.fcad          the model
      AGENTS.md            notes for any AI that works on it, kept up to date by it
      conversation.json    what has been said
      ...                  drawings, scripts, anything the AI or you put there

Open the folder and the conversation goes on where it was, whichever AI is
used. Claude Code and Codex go on with their own session; any other, or one just
switched to, is told what was said before. **New conversation** keeps the old one
under its date. **Save As** copies the folder.

A design that is not saved yet has a folder with the app's data, which moves
into the design's when it is saved. A lone `.fcad` still opens, and is moved into
a folder of its own when it is saved.

Claude Code is started with its owner's settings and not with any in the
design's folder, because a design from someone else could bring settings that run
a program.

## Voice

`Ctrl+M`, or the microphone. Whisper (`third_party/whisper`, whisper.cpp with the
"base" English model) is built into the program and its model sits beside it, so
there is nothing to install and nothing said leaves the computer. Enter while
speaking stops and sends; Escape forgets it. `FACECAD_WHISPER_MODEL` names
another ggml model, for other languages or a slower and better one.

## Code

- `Tools`: the tools, and the short names geometry goes by (`face:12`).
- `Mcp`: the same tools as an MCP server. `facecad --mcp <socket>` is the pipe an
  outside program starts.
- `Agent`: Claude Code, Codex and ACP. `Api`: the four HTTP formats.
- `Media`: pictures, video and what each connection is sent of them.
- `Outside`: the shell and web pages for API models. `Voice`: the microphone and Whisper.
- `Panel`, `Pieces`, `ConnectionsDialog`, `Connections`: what is on screen, and what is kept.
- `SelfTestAi`: `facecad --selftest --only ai`. Nothing in it leaves the computer.
