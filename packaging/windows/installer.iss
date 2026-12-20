; Inno Setup script for Castor Inspector.  Built by the GitHub Actions workflow:
;   iscc /DAppVersion=0.1.0 packaging\windows\installer.iss
#ifndef AppVersion
  #define AppVersion "0.1.0"
#endif

[Setup]
AppId={{6C9F4E0B-3E0E-4C59-9C1D-2B7A1F3D5E11}
AppName=Castor Inspector
AppVersion={#AppVersion}
AppPublisher=Castor
DefaultDirName={autopf}\Castor Inspector
DefaultGroupName=Castor Inspector
OutputDir=..\..\dist
OutputBaseFilename=CastorInspector-{#AppVersion}-setup
SetupIconFile=inspector.ico
UninstallDisplayIcon={app}\CastorInspector.exe
Compression=lzma2
SolidCompression=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesInstallIn64BitMode=x64compatible
WizardStyle=modern

[Files]
Source: "..\..\dist\CastorInspector\*"; DestDir: "{app}"; Flags: recursesubdirs ignoreversion

[Icons]
Name: "{group}\Castor Inspector"; Filename: "{app}\CastorInspector.exe"
Name: "{autodesktop}\Castor Inspector"; Filename: "{app}\CastorInspector.exe"; Tasks: desktopicon

[Tasks]
Name: "desktopicon"; Description: "Create a desktop shortcut"; Flags: unchecked

[Run]
Filename: "{app}\CastorInspector.exe"; Description: "Start Castor Inspector"; Flags: nowait postinstall skipifsilent
