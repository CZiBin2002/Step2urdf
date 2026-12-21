!macro NSIS_HOOK_POSTINSTALL
  ClearErrors
  ${GetOptions} $InstallerArgs "/NOPATH" $0
  ${If} ${Errors}
    nsExec::Exec '"$INSTDIR\engine\runtime\python.exe" -B "$INSTDIR\engine\path_entry.py" install'
    Pop $0
  ${EndIf}
!macroend

!macro NSIS_HOOK_PREUNINSTALL
  nsExec::Exec '"$INSTDIR\engine\runtime\python.exe" -B "$INSTDIR\engine\path_entry.py" uninstall'
  Pop $0
!macroend
