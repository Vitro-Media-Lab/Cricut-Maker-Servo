# Cricut serial bridge: talks to the Cricut over USB and lets another program
# (Claude, during bring-up) drive it through two files next to this script.
#
#   in.txt    commands, one per line, appended by whoever is driving; sent in order
#   out.log   everything sent (>) and received (<), with the time
#
# Lines are streamed as GRBL's own streaming protocol has it: as many as fit
# in the firmware's receive buffer (900 of its 1023 bytes) are in flight, and
# each "ok" or "error" frees the line it answers. These go at once:
#   ?  !  ~        status, feed hold, resume (GRBL realtime characters)
#   ^X             Ctrl-X: stop and reset (also empties the queue)
#   ^CLEAR         empties the queue without sending anything
#   ^RELOAD        restarts this script (to pick up a new version of it)
# Lines starting with ; are comments and are skipped.
#
# Only one program can have the port: disconnect Vitro Studio first. If the
# Cricut isn't found or the port is busy, this keeps trying every 2 seconds.
# Pass a port to skip the search:  bridge.ps1 COM5
# Close the window to stop.

$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$inFile = Join-Path $here 'in.txt'
$outFile = Join-Path $here 'out.log'
$utf8 = New-Object System.Text.UTF8Encoding($false)
if (-not (Test-Path $inFile)) { [System.IO.File]::WriteAllText($inFile, '', $utf8) }

function Log([string]$s) {
  $line = (Get-Date).ToString('HH:mm:ss.fff') + ' ' + $s
  [System.IO.File]::AppendAllText($outFile, $line + "`n", $utf8)
  Write-Host $line
}

# Lines received in one read, logged with one write: a recording's data ([TRD:...], [SRD:...])
# comes hundreds of lines at a time, and a console line and a file write for each was slow
# enough to lose some of them. Data lines go to the file only; the window shows how many.
$pending = New-Object System.Text.StringBuilder
$dataLines = 0
function Queue-Log([string]$s) {
  $line = (Get-Date).ToString('HH:mm:ss.fff') + ' ' + $s
  [void]$script:pending.Append($line).Append("`n")
  if ($s -like '< `[TRD:*' -or $s -like '< `[SRD:*') { $script:dataLines++ } else {
    if ($script:dataLines) { Write-Host "   ($($script:dataLines) data lines)"; $script:dataLines = 0 }
    Write-Host $line
  }
}
function Flush-Log {
  if ($script:pending.Length) { [System.IO.File]::AppendAllText($outFile, $script:pending.ToString(), $utf8); [void]$script:pending.Clear() }
}

# The Cricut's USB serial port, by the IDs CutcutGo and this firmware use (VID 04D8, PID 000A).
function Find-Port {
  $dev = Get-CimInstance Win32_PnPEntity -ErrorAction SilentlyContinue |
    Where-Object { $_.DeviceID -like 'USB\VID_04D8&PID_000A*' -and $_.Name -match '\((COM\d+)\)' } |
    Select-Object -First 1
  if ($dev -and $dev.Name -match '\((COM\d+)\)') { return $Matches[1] }
  return $null
}

$given = if ($args.Count -gt 0) { [string]$args[0] } else { $null }
$pos = (Get-Item $inFile).Length          # start at the end: commands left from before are not sent
$queue = New-Object System.Collections.Generic.Queue[string]
$inflight = New-Object System.Collections.Generic.Queue[int]
$bytes = 0
$LIMIT = 900
$port = $null
$rx = ''
$lastNote = ''
Log '== bridge started'

function Note([string]$s) {
  if ($s -ne $script:lastNote) { Log "== $s"; $script:lastNote = $s }
}

while ($true) {
  if ($null -eq $port -or -not $port.IsOpen) {
    $name = if ($given) { $given } else { Find-Port }
    if (-not $name) { Note 'no Cricut found on USB; waiting'; Start-Sleep -Seconds 2; continue }
    try {
      $port = New-Object System.IO.Ports.SerialPort $name, 115200
      $port.DtrEnable = $true
      $port.RtsEnable = $true
      $port.WriteTimeout = 2000
      $port.ReadBufferSize = 1048576   # a recording's data arrives faster than the loop takes it: room, so none is lost
      $port.Open()
      $rx = ''; $inflight.Clear(); $bytes = 0
      Note "connected on $name"
    } catch {
      Note "can't open ${name} (is Vitro Studio still connected?): $($_.Exception.Message)"
      $port = $null; Start-Sleep -Seconds 2; continue
    }
  }
  try {
    # Bytes in, as lines.
    if ($port.BytesToRead -gt 0) {
      $rx += $port.ReadExisting()
      $start = 0
      while (($i = $rx.IndexOf("`n", $start)) -ge 0) {
        $l = $rx.Substring($start, $i - $start).TrimEnd("`r")
        $start = $i + 1
        if ($l -eq '') { continue }
        Queue-Log "< $l"
        if ($l -eq 'ok' -or $l -like 'error*') { if ($inflight.Count -gt 0) { $bytes -= $inflight.Dequeue() } }
        elseif ($l -like 'Grbl*') { $inflight.Clear(); $bytes = 0 }
      }
      $rx = $rx.Substring($start)
      Flush-Log
    }
    # New commands from the file (only whole lines).
    $len = (Get-Item $inFile).Length
    if ($len -lt $pos) { $pos = 0 }
    if ($len -gt $pos) {
      $fs = [System.IO.File]::Open($inFile, 'Open', 'Read', 'ReadWrite')
      [void]$fs.Seek($pos, 'Begin')
      $buf = New-Object byte[] ($len - $pos)
      $got = $fs.Read($buf, 0, $buf.Length)
      $fs.Close()
      $text = $utf8.GetString($buf, 0, $got)
      $last = $text.LastIndexOf("`n")
      if ($last -ge 0) {
        $pos += $utf8.GetByteCount($text.Substring(0, $last + 1))
        foreach ($c in $text.Substring(0, $last).Split("`n")) {
          $c = $c.Trim()
          if ($c -eq '' -or $c.StartsWith(';')) { continue }
          if ($c -eq '^X') { $port.Write([byte[]]@(0x18), 0, 1); $queue.Clear(); $inflight.Clear(); $bytes = 0; Log '> ^X (reset)' }
          elseif ($c -eq '^CLEAR') { $queue.Clear(); $inflight.Clear(); $bytes = 0; Log '== queue cleared' }
          elseif ($c -eq '^RELOAD') { Log '== reloading'; try { $port.Close() } catch {}; exit 3 }
          elseif ($c -eq '?' -or $c -eq '!' -or $c -eq '~') { $port.Write($c); Log "> $c" }
          else { $queue.Enqueue($c) }
        }
      }
    }
    # As many lines as fit in the firmware's buffer.
    while ($queue.Count -gt 0 -and ($bytes + $queue.Peek().Length + 1) -le $LIMIT) {
      $c = $queue.Dequeue()
      $port.Write($c + "`n")
      $inflight.Enqueue($c.Length + 1)
      $bytes += $c.Length + 1
      Log "> $c"
    }
  } catch {
    Note "lost the Cricut: $($_.Exception.Message)"
    try { $port.Close() } catch {}
    $port = $null
    Start-Sleep -Seconds 1
    continue
  }
  if ($queue.Count -gt 0 -or $inflight.Count -gt 0) { Start-Sleep -Milliseconds 2 } else { Start-Sleep -Milliseconds 15 }
}
