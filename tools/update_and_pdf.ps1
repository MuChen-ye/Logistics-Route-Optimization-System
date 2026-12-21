param([string]$InFile, [string]$PdfOut = "")
$ErrorActionPreference = 'Stop'
$app = $null
$doc = $null
try {
    $app = New-Object -ComObject Word.Application
    $app.Visible = $false
    $app.DisplayAlerts = 0
    $app.AutomationSecurity = 3
    $doc = $app.Documents.Open($InFile, $false, $false, $false)
    # 更新目录域与全部页眉页脚字段
    try { $doc.Fields.Update() | Out-Null } catch { Write-Output ("Fields.Update warning: " + $_.Exception.Message) }
    if ($doc.TablesOfContents.Count -gt 0) {
        for ($i = 1; $i -le $doc.TablesOfContents.Count; $i++) { $doc.TablesOfContents.Item($i).Update() | Out-Null }
    }
    # Compact the three generated TOC levels so the full contents fit on one page.
    for ($si = 1; $si -le $doc.Styles.Count; $si++) {
        try {
            $st = $doc.Styles.Item($si)
            if ($st.Type -eq 1 -and $st.NameLocal -match '^(?i)toc [123]$') {
                $st.ParagraphFormat.SpaceBefore = 0
                $st.ParagraphFormat.SpaceAfter = 0
                $st.ParagraphFormat.LineSpacingRule = 0
            }
        } catch {}
    }
    if ($doc.TablesOfContents.Count -gt 0) {
        for ($i = 1; $i -le $doc.TablesOfContents.Count; $i++) { $doc.TablesOfContents.Item($i).Update() | Out-Null }
    }
    $doc.Repaginate()
    $pages = $doc.ComputeStatistics(2)
    $words = $doc.ComputeStatistics(0)
    $chars = $doc.ComputeStatistics(3)
    $doc.Save()
    Write-Output ("OK pages=$pages words=$words chars=$chars")
    if ($PdfOut -ne "") {
        $doc.ExportAsFixedFormat($PdfOut, 17)
        Write-Output ("PDF " + $PdfOut)
    }
} catch {
    Write-Output ("ERR " + $_.Exception.Message)
    exit 1
} finally {
    if ($doc -ne $null) { try { $doc.Close($false) } catch {} }
    if ($app -ne $null) { try { $app.Quit() } catch {} }
    [GC]::Collect(); [GC]::WaitForPendingFinalizers()
}
