# Editing Pi scripts on the PC

The Pi runs its own copy. Edits in OneDrive have no effect until you copy the file over. 

**Copying a script to the Pi**

Run this in PowerShell on the PC: `scp "<PC-PATH>\<FILE>" pi:~/scripts/<FILE>`  

* Permissions: overwriting an existing file keeps its permissions, so no chmod is needed. A new file needs `chmod +x ~/scripts/<FILE>` once.  
* Line endings: Notepad++ must show Unix (LF) in the bottom bar. If you’re unsure, run `sed -i 's/\r$//' ~/scripts/<FILE>` on the Pi; it’s harmless if already LF.  
* Filename: use the real name on disk (ls ~/scripts), not a name mentioned in a comment inside the script.  