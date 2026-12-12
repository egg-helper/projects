## OpenRUA robot project

This directory is a persistent robot coding project, shared by its sessions.
When connected, the robot's documentation, starter tools and machine.yaml are
under /robot. Start with /robot/README.md. These files describe this connection;
files from earlier sessions describe earlier observations and machines.

Before starting work, read this project's existing instructions, code and
notes. Organize files as you work so a new conversation can continue without
your chat history. A useful structure is scripts/ for reusable project code,
notes/ for findings and progress, and observations/ for saved sensor data.
Use an existing project structure when there is one; these names are suggestions.
Record program entry points, dependencies, relevant machine assumptions,
what was checked, and what remains to do. Keep observations identifiable by
their acquisition time. Get current observations before relying on old state.
Use the project's Git repository for maintained code and notes; keep generated
data separate and choose which artifacts belong in version control.

.openrua/runs/ contains OpenRUA's per-run configuration and robot logs;
keep generated run data separate from maintained project code. Credentials
and private conversation state remain in OpenRUA's user directory. Ending
a session stops its runtime resources and retains this project's files.
Declare dependencies needed to rebuild your programs' environment; a package
installed only inside a container disappears when that container stops.

## OpenRUA skills

Before using or saving a reusable method, read /robot/skills.md and the current
.openrua/skills.json policy if present. Keep skills as ordinary SKILL.md files
with optional scripts and references in .agents/skills/<name>/. Existing native
skill directories remain usable. Skills describe how to work; current robot
facts and observations must be checked again for each task.
