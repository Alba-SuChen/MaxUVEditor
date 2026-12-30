# -*- coding: utf-8 -*-
param(
    [switch]$SilentInstall,
    [switch]$SilentUninstall,
    [switch]$DryRunGui,
    [string]$TargetDir = ""
)

$ErrorActionPreference = "Stop"

$AppVersion = "v0.2.1"
$ScriptPath = $MyInvocation.MyCommand.Path
$ScriptDir = Split-Path -Parent $ScriptPath
$ParentDir = Split-Path -Parent $ScriptDir
$VersionFile = Join-Path $ParentDir "VERSION"
if (Test-Path -LiteralPath $VersionFile -PathType Leaf) {
    $RawVer = (Get-Content -LiteralPath $VersionFile -Raw).Trim()
    if ($RawVer -match '^\d+\.\d+\.\d+$') {
        $AppVersion = "v$RawVer"
    }
}

function Resolve-SourceFile {
    param([string[]]$Candidates)
    foreach ($p in $Candidates) {
        if ($p -and (Test-Path -LiteralPath $p -PathType Leaf)) {
            return (Resolve-Path -LiteralPath $p).Path
        }
    }
    return ""
}

$SourceGup = Resolve-SourceFile @(
    (Join-Path $ScriptDir "MaxUVEditor.gup"),
    (Join-Path $ParentDir "MaxUVEditor.gup"),
    (Join-Path $ParentDir "build\bin\maxplugin\Release\MaxUVEditor.gup")
)

$SourceIcon = Resolve-SourceFile @(
    (Join-Path $ScriptDir "MaxUVEditor_icon.png"),
    (Join-Path $ParentDir "MaxUVEditor_icon.png"),
    (Join-Path $ParentDir "assets\icons\MaxUVEditor_icon.png"),
    (Join-Path $ParentDir "assets\icons\MaxUVDock_icon.png")
)

$SourceIco = Resolve-SourceFile @(
    (Join-Path $ScriptDir "MaxUVEditor_icon.ico"),
    (Join-Path $ParentDir "MaxUVEditor_icon.ico"),
    (Join-Path $ParentDir "assets\icons\MaxUVEditor_icon.ico")
)

function Find-MaxPluginsDir {
    if ($TargetDir -and $TargetDir.Trim().Length -gt 0) {
        return $TargetDir.Trim()
    }
    $regPaths = @(
        "HKLM:\SOFTWARE\Autodesk\3dsMax\22.0",
        "HKLM:\SOFTWARE\WOW6432Node\Autodesk\3dsMax\22.0"
    )
    foreach ($rp in $regPaths) {
        try {
            $item = Get-ItemProperty -Path $rp -ErrorAction SilentlyContinue
            if ($item -and $item.Installdir) {
                $cand = Join-Path $item.Installdir "plugins"
                if (Test-Path -LiteralPath $cand -PathType Container) {
                    return $cand
                }
            }
        } catch {}
    }
    $fallbacks = @(
        "D:\Program Files\Autodesk\3ds Max 2020\plugins",
        "C:\Program Files\Autodesk\3ds Max 2020\plugins",
        "E:\Program Files\Autodesk\3ds Max 2020\plugins"
    )
    foreach ($fb in $fallbacks) {
        if (Test-Path -LiteralPath $fb -PathType Container) {
            return $fb
        }
    }
    return "D:\Program Files\Autodesk\3ds Max 2020\plugins"
}

function Test-DirWritable {
    param([string]$DirPath)
    if (-not (Test-Path -LiteralPath $DirPath -PathType Container)) {
        return $false
    }
    $probe = Join-Path $DirPath (".muv_write_test_" + [guid]::NewGuid().ToString("N") + ".tmp")
    try {
        [System.IO.File]::WriteAllText($probe, "ok")
        Remove-Item -LiteralPath $probe -Force -ErrorAction SilentlyContinue
        return $true
    } catch {
        return $false
    }
}

function Test-MaxRunning {
    $procs = Get-Process -Name "3dsmax" -ErrorAction SilentlyContinue
    return ($null -ne $procs -and $procs.Count -gt 0)
}

function Invoke-InstallCore {
    param([string]$DestDir)
    if (-not $SourceGup) {
        return @{ Ok = $false; Kind = "warn"; Message = "未找到插件本体 MaxUVEditor.gup，请确认安装包文件完整。" }
    }
    if (-not $DestDir -or -not (Test-Path -LiteralPath $DestDir -PathType Container)) {
        return @{ Ok = $false; Kind = "warn"; Message = "目标插件目录不存在，请点击「浏览…」选择 3ds Max 2020 的 plugins 目录。" }
    }
    if (-not $SilentInstall -and (Test-MaxRunning)) {
        return @{ Ok = $false; Kind = "warn"; Message = "检测到 3ds Max 正在运行，请先关闭 3ds Max 后再执行安装或更新。" }
    }
    try {
        # 清理旧名称残留，避免同一 Class_ID 重复加载
        $oldGup = Join-Path $DestDir "MaxUVDock.gup"
        if (Test-Path -LiteralPath $oldGup -PathType Leaf) {
            Remove-Item -LiteralPath $oldGup -Force
        }
        $oldIcon = Join-Path $DestDir "MaxUVDock_icon.png"
        if (Test-Path -LiteralPath $oldIcon -PathType Leaf) {
            Remove-Item -LiteralPath $oldIcon -Force
        }
        Copy-Item -LiteralPath $SourceGup -Destination (Join-Path $DestDir "MaxUVEditor.gup") -Force
        if ($SourceIcon) {
            Copy-Item -LiteralPath $SourceIcon -Destination (Join-Path $DestDir "MaxUVEditor_icon.png") -Force
        }
        if ($SourceIco) {
            Copy-Item -LiteralPath $SourceIco -Destination (Join-Path $DestDir "MaxUVEditor_icon.ico") -Force
        }
        return @{
            Ok = $true
            Kind = "success"
            Message = "安装/更新完成！重启 3ds Max 2020 后，顶部工具栏将自动出现 26×26 图标按钮（也可从菜单 MaxUVEditor 打开）。"
        }
    } catch {
        return @{
            Ok = $false
            Kind = "warn"
            Message = ("写入目标目录失败：" + $_.Exception.Message + "（请尝试以管理员身份运行或先关闭 3ds Max）")
        }
    }
}

function Invoke-UninstallCore {
    param([string]$DestDir)
    if (-not $DestDir -or -not (Test-Path -LiteralPath $DestDir -PathType Container)) {
        return @{ Ok = $false; Kind = "warn"; Message = "目标插件目录不存在，无法卸载。" }
    }
    if (-not $SilentUninstall -and (Test-MaxRunning)) {
        return @{ Ok = $false; Kind = "warn"; Message = "检测到 3ds Max 正在运行，请先关闭 3ds Max 后再卸载。" }
    }
    $targets = @(
        (Join-Path $DestDir "MaxUVEditor.gup"),
        (Join-Path $DestDir "MaxUVEditor_icon.png"),
        (Join-Path $DestDir "MaxUVEditor_icon.ico"),
        (Join-Path $DestDir "MaxUVDock.gup"),
        (Join-Path $DestDir "MaxUVDock_icon.png")
    )
    $removedAny = $false
    try {
        foreach ($t in $targets) {
            if (Test-Path -LiteralPath $t -PathType Leaf) {
                Remove-Item -LiteralPath $t -Force
                $removedAny = $true
            }
        }
        if ($removedAny) {
            return @{ Ok = $true; Kind = "success"; Message = "已干净卸载 MaxUVEditor 插件及工具栏图标。下次启动 3ds Max 将不再加载。" }
        } else {
            return @{ Ok = $true; Kind = "info"; Message = "当前目标目录未检测到已安装的 MaxUVEditor 插件。" }
        }
    } catch {
        return @{
            Ok = $false
            Kind = "warn"
            Message = ("卸载失败：" + $_.Exception.Message + "（请确认 3ds Max 已关闭且具备目录写入权限）")
        }
    }
}

# ---- 静默命令行模式 ----
$DetectedDir = Find-MaxPluginsDir
if ($SilentInstall) {
    $res = Invoke-InstallCore -DestDir $DetectedDir
    Write-Output ("[MaxUVEditor] " + $res.Message)
    if ($res.Ok) { exit 0 } else { exit 1 }
}
if ($SilentUninstall) {
    $res = Invoke-UninstallCore -DestDir $DetectedDir
    Write-Output ("[MaxUVEditor] " + $res.Message)
    if ($res.Ok) { exit 0 } else { exit 1 }
}

# ---- 图形化暖灰莫兰迪安装/卸载向导（WPF） ----
Add-Type -AssemblyName PresentationFramework
Add-Type -AssemblyName PresentationCore
Add-Type -AssemblyName WindowsBase
Add-Type -AssemblyName System.Windows.Forms

[xml]$xaml = @"
<Window xmlns="http://schemas.microsoft.com/winfx/2006/xaml/presentation"
        xmlns:x="http://schemas.microsoft.com/winfx/2006/xaml"
        Title="MaxUVEditor 安装与卸载向导"
        Width="540" Height="420"
        WindowStartupLocation="CenterScreen"
        ResizeMode="NoResize"
        Background="#DDD7CE"
        FontFamily="Microsoft YaHei UI, Segoe UI"
        Foreground="#383532">
    <Window.Resources>
        <Style x:Key="PrimaryBtn" TargetType="Button">
            <Setter Property="Foreground" Value="#F7F5F0"/>
            <Setter Property="FontWeight" Value="SemiBold"/>
            <Setter Property="FontSize" Value="13"/>
            <Setter Property="Height" Value="36"/>
            <Setter Property="Padding" Value="18,0"/>
            <Setter Property="Cursor" Value="Hand"/>
            <Setter Property="Template">
                <Setter.Value>
                    <ControlTemplate TargetType="Button">
                        <Border x:Name="bd" CornerRadius="8" BorderBrush="#6D878C" BorderThickness="1">
                            <Border.Background>
                                <LinearGradientBrush StartPoint="0,0" EndPoint="1,0">
                                    <GradientStop Color="#79949A" Offset="0"/>
                                    <GradientStop Color="#87A098" Offset="1"/>
                                </LinearGradientBrush>
                            </Border.Background>
                            <ContentPresenter HorizontalAlignment="Center" VerticalAlignment="Center"/>
                        </Border>
                        <ControlTemplate.Triggers>
                            <Trigger Property="IsMouseOver" Value="True">
                                <Setter TargetName="bd" Property="Background">
                                    <Setter.Value>
                                        <LinearGradientBrush StartPoint="0,0" EndPoint="1,0">
                                            <GradientStop Color="#6B868C" Offset="0"/>
                                            <GradientStop Color="#78928A" Offset="1"/>
                                        </LinearGradientBrush>
                                    </Setter.Value>
                                </Setter>
                            </Trigger>
                            <Trigger Property="IsEnabled" Value="False">
                                <Setter TargetName="bd" Property="Opacity" Value="0.55"/>
                            </Trigger>
                        </ControlTemplate.Triggers>
                    </ControlTemplate>
                </Setter.Value>
            </Setter>
        </Style>

        <Style x:Key="DangerBtn" TargetType="Button">
            <Setter Property="Foreground" Value="#8F524B"/>
            <Setter Property="FontWeight" Value="SemiBold"/>
            <Setter Property="FontSize" Value="13"/>
            <Setter Property="Height" Value="36"/>
            <Setter Property="Padding" Value="16,0"/>
            <Setter Property="Cursor" Value="Hand"/>
            <Setter Property="Template">
                <Setter.Value>
                    <ControlTemplate TargetType="Button">
                        <Border x:Name="bd" CornerRadius="8" Background="#E2D4D1" BorderBrush="#C8A7A1" BorderThickness="1">
                            <ContentPresenter HorizontalAlignment="Center" VerticalAlignment="Center"/>
                        </Border>
                        <ControlTemplate.Triggers>
                            <Trigger Property="IsMouseOver" Value="True">
                                <Setter TargetName="bd" Property="Background" Value="#B97B73"/>
                                <Setter TargetName="bd" Property="BorderBrush" Value="#A56A62"/>
                                <Setter Property="Foreground" Value="#FAF7F4"/>
                            </Trigger>
                            <Trigger Property="IsEnabled" Value="False">
                                <Setter TargetName="bd" Property="Opacity" Value="0.45"/>
                            </Trigger>
                        </ControlTemplate.Triggers>
                    </ControlTemplate>
                </Setter.Value>
            </Setter>
        </Style>

        <Style x:Key="SecondaryBtn" TargetType="Button">
            <Setter Property="Foreground" Value="#3E3B37"/>
            <Setter Property="FontSize" Value="12"/>
            <Setter Property="Height" Value="32"/>
            <Setter Property="Padding" Value="12,0"/>
            <Setter Property="Cursor" Value="Hand"/>
            <Setter Property="Template">
                <Setter.Value>
                    <ControlTemplate TargetType="Button">
                        <Border x:Name="bd" CornerRadius="7" Background="#CFC8BE" BorderBrush="#BCB4A8" BorderThickness="1">
                            <ContentPresenter HorizontalAlignment="Center" VerticalAlignment="Center"/>
                        </Border>
                        <ControlTemplate.Triggers>
                            <Trigger Property="IsMouseOver" Value="True">
                                <Setter TargetName="bd" Property="Background" Value="#C4BDB2"/>
                            </Trigger>
                        </ControlTemplate.Triggers>
                    </ControlTemplate>
                </Setter.Value>
            </Setter>
        </Style>
    </Window.Resources>

    <Grid Margin="18">
        <Grid.RowDefinitions>
            <RowDefinition Height="Auto"/>
            <RowDefinition Height="12"/>
            <RowDefinition Height="Auto"/>
            <RowDefinition Height="12"/>
            <RowDefinition Height="Auto"/>
            <RowDefinition Height="*"/>
            <RowDefinition Height="Auto"/>
        </Grid.RowDefinitions>

        <!-- 顶部莫兰迪标题卡片 -->
        <Border Grid.Row="0" CornerRadius="13" BorderBrush="#C8C0B5" BorderThickness="1" Padding="16,14">
            <Border.Background>
                <LinearGradientBrush StartPoint="0,0" EndPoint="1,1">
                    <GradientStop Color="#E8E3DB" Offset="0"/>
                    <GradientStop Color="#E4E1DA" Offset="0.55"/>
                    <GradientStop Color="#DCE2DD" Offset="1"/>
                </LinearGradientBrush>
            </Border.Background>
            <DockPanel LastChildFill="True">
                <Border Width="48" Height="48" CornerRadius="10" Background="#D5CFC5" BorderBrush="#C2BAB0" BorderThickness="1" Margin="0,0,14,0" DockPanel.Dock="Left" ClipToBounds="True">
                    <Image x:Name="AppIconImg" Width="46" Height="46" Stretch="Uniform"/>
                </Border>
                <StackPanel VerticalAlignment="Center">
                    <StackPanel Orientation="Horizontal" VerticalAlignment="Center">
                        <TextBlock Text="MaxUVEditor" FontSize="19" FontWeight="Bold" Foreground="#363330" VerticalAlignment="Center"/>
                        <Border CornerRadius="6" Background="#DAE1E5" BorderBrush="#BAC7CE" BorderThickness="1" Padding="7,2" Margin="10,0,0,0" VerticalAlignment="Center">
                            <TextBlock x:Name="VersionBadgeText" Text="v0.2.0" FontSize="11" FontWeight="SemiBold" Foreground="#4D6673"/>
                        </Border>
                        <Border x:Name="StatusPill" CornerRadius="10" Background="#D5CFC7" BorderBrush="#BEB7AE" BorderThickness="1" Padding="9,2" Margin="8,0,0,0" VerticalAlignment="Center">
                            <TextBlock x:Name="StatusPillText" Text="○ 未安装" FontSize="11" FontWeight="SemiBold" Foreground="#69645E"/>
                        </Border>
                    </StackPanel>
                    <TextBlock x:Name="SubtitleText" Text="UV 编辑器 (3ds Max 专版) v0.2.1 中文版 · 原生 C++ 插件安装向导" FontSize="12" Foreground="#6E6A64" Margin="0,5,0,0"/>
                </StackPanel>
            </DockPanel>
        </Border>

        <!-- 路径与组件信息卡片 -->
        <Border Grid.Row="2" CornerRadius="11" Background="#E7E2DA" BorderBrush="#CCC5BA" BorderThickness="1" Padding="15,13">
            <StackPanel>
                <TextBlock Text="3ds Max 2020 插件目标路径 (plugins)" FontSize="12" FontWeight="SemiBold" Foreground="#4B4742" Margin="0,0,0,7"/>
                <DockPanel LastChildFill="True">
                    <Button x:Name="BrowseBtn" Content="浏览…" Style="{StaticResource SecondaryBtn}" Width="72" Margin="8,0,0,0" DockPanel.Dock="Right"/>
                    <TextBox x:Name="PathTextBox" Height="32" VerticalContentAlignment="Center" Padding="8,0"
                             Background="#D5CFC5" Foreground="#3D3A36" BorderBrush="#BFB7AC" BorderThickness="1"
                             FontSize="12" IsReadOnly="False"/>
                </DockPanel>
                <StackPanel Orientation="Horizontal" Margin="0,11,0,0">
                    <TextBlock x:Name="CheckGupText" Text="○ 插件本体 MaxUVEditor.gup" FontSize="12" Foreground="#7E7972" Margin="0,0,18,0"/>
                    <TextBlock x:Name="CheckIconText" Text="○ 工具栏图标 MaxUVEditor_icon.png" FontSize="12" Foreground="#7E7972"/>
                </StackPanel>
            </StackPanel>
        </Border>

        <!-- 状态提示条 -->
        <Border x:Name="NoticeBanner" Grid.Row="4" CornerRadius="9" Background="#D6D0C7" BorderBrush="#C2BAB0" BorderThickness="1" Padding="12,10">
            <TextBlock x:Name="NoticeText" Text="准备就绪：点击「安装 / 更新」即可部署到 3ds Max 2020，并在顶部自动挂载 26×26 快捷图标工具栏。"
                       FontSize="12" Foreground="#59554F" TextWrapping="Wrap"/>
        </Border>

        <!-- 底部操作按钮栏 -->
        <DockPanel Grid.Row="6" LastChildFill="False">
            <Button x:Name="UninstallBtn" Content="卸载" Style="{StaticResource DangerBtn}" Width="96" DockPanel.Dock="Left"/>
            <Button x:Name="CloseBtn" Content="关闭" Style="{StaticResource SecondaryBtn}" Height="36" Width="82" Margin="10,0,0,0" DockPanel.Dock="Right"/>
            <Button x:Name="InstallBtn" Content="安装 / 更新" Style="{StaticResource PrimaryBtn}" Width="140" DockPanel.Dock="Right"/>
        </DockPanel>
    </Grid>
</Window>
"@

$reader = New-Object System.Xml.XmlNodeReader $xaml
$window = [Windows.Markup.XamlReader]::Load($reader)

$AppIconImg       = $window.FindName("AppIconImg")
$VersionBadgeText = $window.FindName("VersionBadgeText")
$SubtitleText     = $window.FindName("SubtitleText")
$StatusPill       = $window.FindName("StatusPill")
$StatusPillText   = $window.FindName("StatusPillText")
$PathTextBox      = $window.FindName("PathTextBox")
$BrowseBtn        = $window.FindName("BrowseBtn")
$CheckGupText     = $window.FindName("CheckGupText")
$CheckIconText    = $window.FindName("CheckIconText")
$NoticeBanner     = $window.FindName("NoticeBanner")
$NoticeText       = $window.FindName("NoticeText")
$InstallBtn       = $window.FindName("InstallBtn")
$UninstallBtn     = $window.FindName("UninstallBtn")
$CloseBtn         = $window.FindName("CloseBtn")

$VersionBadgeText.Text = $AppVersion
if ($SubtitleText) {
    $SubtitleText.Text = "UV 编辑器 (3ds Max 专版) $AppVersion 中文版 · 原生 C++ 插件安装向导"
}
$PathTextBox.Text = $DetectedDir

if ($SourceIco -and (Test-Path -LiteralPath $SourceIco -PathType Leaf)) {
    try {
        $winIco = New-Object System.Windows.Media.Imaging.BitmapImage
        $winIco.BeginInit()
        $winIco.CacheOption = [System.Windows.Media.Imaging.BitmapCacheOption]::OnLoad
        $winIco.UriSource = New-Object System.Uri($SourceIco)
        $winIco.EndInit()
        $window.Icon = $winIco
    } catch {}
}

if ($SourceIcon -and (Test-Path -LiteralPath $SourceIcon -PathType Leaf)) {
    try {
        $bmp = New-Object System.Windows.Media.Imaging.BitmapImage
        $bmp.BeginInit()
        $bmp.CacheOption = [System.Windows.Media.Imaging.BitmapCacheOption]::OnLoad
        $bmp.UriSource = New-Object System.Uri($SourceIcon)
        $bmp.EndInit()
        $AppIconImg.Source = $bmp
    } catch {}
}

$BrushConverter = New-Object System.Windows.Media.BrushConverter
function Set-Notice {
    param([string]$Kind, [string]$Text)
    $NoticeText.Text = $Text
    switch ($Kind) {
        "success" {
            $NoticeBanner.Background  = $BrushConverter.ConvertFromString("#D7E1D9")
            $NoticeBanner.BorderBrush = $BrushConverter.ConvertFromString("#B1C3B4")
            $NoticeText.Foreground    = $BrushConverter.ConvertFromString("#3E5D4B")
        }
        "warn" {
            $NoticeBanner.Background  = $BrushConverter.ConvertFromString("#E3D5D2")
            $NoticeBanner.BorderBrush = $BrushConverter.ConvertFromString("#CAAAA4")
            $NoticeText.Foreground    = $BrushConverter.ConvertFromString("#884D46")
        }
        default {
            $NoticeBanner.Background  = $BrushConverter.ConvertFromString("#D6D0C7")
            $NoticeBanner.BorderBrush = $BrushConverter.ConvertFromString("#C2BAB0")
            $NoticeText.Foreground    = $BrushConverter.ConvertFromString("#59554F")
        }
    }
}

function Refresh-Status {
    $dir = $PathTextBox.Text.Trim()
    $gupInstalled = ($dir -and ((Test-Path -LiteralPath (Join-Path $dir "MaxUVEditor.gup") -PathType Leaf) -or (Test-Path -LiteralPath (Join-Path $dir "MaxUVDock.gup") -PathType Leaf)))
    $iconInstalled = ($dir -and ((Test-Path -LiteralPath (Join-Path $dir "MaxUVEditor_icon.png") -PathType Leaf) -or (Test-Path -LiteralPath (Join-Path $dir "MaxUVDock_icon.png") -PathType Leaf)))

    if ($gupInstalled) {
        $StatusPill.Background  = $BrushConverter.ConvertFromString("#D8E2DA")
        $StatusPill.BorderBrush = $BrushConverter.ConvertFromString("#B3C4B6")
        $StatusPillText.Foreground = $BrushConverter.ConvertFromString("#486855")
        $StatusPillText.Text = "● 已安装"
        $InstallBtn.Content = "更新插件"
        $UninstallBtn.IsEnabled = $true
    } else {
        $StatusPill.Background  = $BrushConverter.ConvertFromString("#D5CFC7")
        $StatusPill.BorderBrush = $BrushConverter.ConvertFromString("#BEB7AE")
        $StatusPillText.Foreground = $BrushConverter.ConvertFromString("#69645E")
        $StatusPillText.Text = "○ 未安装"
        $InstallBtn.Content = "安装 / 更新"
        $UninstallBtn.IsEnabled = $false
    }

    if ($gupInstalled) {
        $CheckGupText.Text = "✓ 插件本体 MaxUVEditor.gup"
        $CheckGupText.Foreground = $BrushConverter.ConvertFromString("#4B6B58")
        $CheckGupText.FontWeight = "SemiBold"
    } else {
        $CheckGupText.Text = "○ 插件本体 MaxUVEditor.gup"
        $CheckGupText.Foreground = $BrushConverter.ConvertFromString("#7E7972")
        $CheckGupText.FontWeight = "Normal"
    }

    if ($iconInstalled) {
        $CheckIconText.Text = "✓ 工具栏图标 MaxUVEditor_icon.png"
        $CheckIconText.Foreground = $BrushConverter.ConvertFromString("#4B6B58")
        $CheckIconText.FontWeight = "SemiBold"
    } else {
        $CheckIconText.Text = "○ 工具栏图标 MaxUVEditor_icon.png"
        $CheckIconText.Foreground = $BrushConverter.ConvertFromString("#7E7972")
        $CheckIconText.FontWeight = "Normal"
    }
}

$PathTextBox.Add_TextChanged({ Refresh-Status })

$BrowseBtn.Add_Click({
    $dlg = New-Object System.Windows.Forms.FolderBrowserDialog
    $dlg.Description = "请选择 3ds Max 2020 的 plugins 目录"
    if ($PathTextBox.Text -and (Test-Path -LiteralPath $PathTextBox.Text)) {
        $dlg.SelectedPath = $PathTextBox.Text
    }
    if ($dlg.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) {
        $PathTextBox.Text = $dlg.SelectedPath
        Refresh-Status
    }
})

$InstallBtn.Add_Click({
    $dest = $PathTextBox.Text.Trim()
    if ((Test-Path -LiteralPath $dest -PathType Container) -and (-not (Test-DirWritable -DirPath $dest))) {
        $ask = [System.Windows.MessageBox]::Show(
            "目标目录需要管理员权限才能写入：`n$dest`n`n是否以管理员身份重新启动安装向导？",
            "需要管理员权限",
            [System.Windows.MessageBoxButton]::YesNo,
            [System.Windows.MessageBoxImage]::Question
        )
        if ($ask -eq [System.Windows.MessageBoxResult]::Yes) {
            Start-Process powershell.exe -Verb RunAs -ArgumentList @(
                "-NoProfile", "-ExecutionPolicy", "Bypass", "-WindowStyle", "Hidden",
                "-File", "`"$ScriptPath`"", "-TargetDir", "`"$dest`""
            )
            $window.Close()
        }
        return
    }
    $res = Invoke-InstallCore -DestDir $dest
    Set-Notice -Kind $res.Kind -Text $res.Message
    Refresh-Status
})

$UninstallBtn.Add_Click({
    $dest = $PathTextBox.Text.Trim()
    $res = Invoke-UninstallCore -DestDir $dest
    Set-Notice -Kind $res.Kind -Text $res.Message
    Refresh-Status
})

$CloseBtn.Add_Click({ $window.Close() })

Refresh-Status
if ($DryRunGui) {
    Write-Output "[MaxUVEditor] GUI XAML loaded successfully."
    exit 0
}
[void]$window.ShowDialog()
