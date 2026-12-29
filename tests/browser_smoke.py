"""Interactive browser checks. Optional dependency: Playwright and Chromium or Edge."""
import argparse
import csv
from pathlib import Path
import tempfile

from playwright.sync_api import sync_playwright, expect

ROOT = Path(__file__).resolve().parents[1]


def run(page, url, local):
    errors = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.goto(url, wait_until="load", timeout=45000)
    el = page.locator
    expect(el("#score")).to_be_visible()
    expect(el("#prev")).to_be_disabled()
    expect(el("#next")).to_be_enabled()
    if local:
        expect(el("nav")).to_be_hidden()
        expect(el("#dataset")).to_have_text("PCD 文件")
    else:
        expect(el("#score")).to_have_text("1.1795")

    def download_rows(name):
        with page.expect_download() as event:
            el("#download").click()
        with tempfile.TemporaryDirectory() as temp:
            file = Path(temp) / event.value.suggested_filename
            event.value.save_as(file)
            assert file.name == f"point-cloud-{name}.csv"
            with file.open(encoding="utf-8", newline="") as f:
                return list(csv.DictReader(f))

    el("#next").click()
    expect(el("#step strong")).to_have_text("1")
    el("#prev").click()
    el("#speed").click()
    el("#play").click()
    expect(el("#step strong")).not_to_have_text("0")
    if el("#play").get_attribute("aria-label") == "暂停":
        el("#play").click()
    el("#timeline").press("End")
    expect(el("#next")).to_be_disabled()
    if not local:
        expect(el("#score")).to_have_text("0.0347")
    el("#options button").first.click()
    expect(el("#next")).to_be_disabled()
    if not local:
        expect(el("#score")).to_have_text("0.3986")
    el("#timeline").press("Home")
    el("#curve").click()
    expect(el("#step strong")).not_to_have_text("0")
    el("#legend button").first.click()
    expect(el("#legend button").first).to_have_attribute("aria-pressed", "false")
    el("#legend button").first.click()
    el("#zoomIn").click()
    el("#top").click()
    expect(el("#top")).to_have_attribute("aria-pressed", "true")
    el("#reset").click()
    expect(el("#top")).to_have_attribute("aria-pressed", "false")
    el("#expand").click()
    expect(el(".expanded")).to_be_visible()
    page.keyboard.press("Escape")
    expect(el(".expanded")).to_have_count(0)
    el("#help").click()
    expect(el("#guide")).to_be_visible()
    page.keyboard.press("Escape")
    rows = download_rows("icp")
    assert len(rows) == page.evaluate("window.LAB.runs.reduce((n,r)=>n+r.steps.length,0)")
    assert ("paired_rmse_m" in rows[0]) != local
    if not local:
        el("[data-mode=filter]").click()
        el("#discrete button").last.click()
        el("#options button").first.click()
        expect(el("#legend button")).to_have_count(1)
        expect(el("#meta")).to_contain_text("0.65 m")
        rows = download_rows("filter")
        assert len(rows) == 4 and int(rows[0]["sampled"]) > int(rows[-1]["sampled"])
        el("[data-mode=groups]").click()
        expect(el(".objects button")).to_have_count(8)
        el(".objects button").last.click()
        expect(el(".stats")).to_contain_text("XYZ")
        el("#discrete button").last.click()
        expect(el(".objects button")).to_have_count(3)
        rows = download_rows("groups")
        assert len(rows) == 30 and rows[-1]["id"] == "3"
    for width in (320, 390, 510, 781, 1024, 1440):
        page.set_viewport_size({"width": width, "height": 830})
        for mode in (["icp"] if local else ["icp", "filter", "groups"]):
            if not local:
                el(f"[data-mode={mode}]").click()
            assert page.evaluate("document.body.scrollWidth <= innerWidth"), (mode, width)
            assert el(".controls:visible").evaluate("e=>e.scrollWidth<=e.clientWidth+1"), (mode, width)
    assert not errors, errors
    print("PASS", "local pair" if local else "yard", "controls, downloads and six viewport widths")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=(ROOT / "docs/index.html").as_uri())
    parser.add_argument("--channel", help="For example msedge, or omit for Playwright Chromium")
    parser.add_argument("--pair", type=Path, help="Also check this generated report's index.html")
    args = parser.parse_args()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel=args.channel)
        run(browser.new_page(), args.url, False)
        if args.pair:
            run(browser.new_page(), args.pair.resolve().as_uri(), True)
        browser.close()
