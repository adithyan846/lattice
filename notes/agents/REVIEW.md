# Review session

You did not write this branch. Find what is wrong with it. Do not edit files.

1. Read `CLAUDE.md`, the task file, the note, then the whole diff against the
   branch it started from.
2. Run the tests yourself. Do not trust the note.
3. Look hardest for: a way the motors keep running when they should stop, or
   stop in the air when they should not; a wrong sign or unit; Q16.16 overflow;
   anything that blocks the 500 Hz loop; a test that would pass even if the
   feature were broken.
4. Report each problem with file, line, and the exact situation that triggers
   it, worst first. If you find nothing, say what you checked.
