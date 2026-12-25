/*
  path_blending.h - path blending (G64) for grblHAL

  Part of grblHAL plugins

  Copyright (c) 2026 Expatria Technologies

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#define PATH_BLENDING_VERSION "0.03"

// Shortest line, in steps, used for approximating blend arcs. The direction of shorter lines is not accurate enough.
#ifndef PATH_BLENDING_MIN_CHORD_STEPS
#define PATH_BLENDING_MIN_CHORD_STEPS 8
#endif

// Maximum number of lines, and planner blocks, used for a blend arc.
#ifndef PATH_BLENDING_MAX_CHORDS
#define PATH_BLENDING_MAX_CHORDS 16
#endif

// Maximum number of lines that can be merged into one by G64 Q, less one. Each requires 12 bytes of RAM.
#ifndef PATH_BLENDING_MAX_MERGE
#define PATH_BLENDING_MAX_MERGE 50
#endif

void path_blending_init (void);
