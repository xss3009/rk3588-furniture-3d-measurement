from __future__ import annotations

import argparse
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
DEFAULT_URL = "http://127.0.0.1:8088"


def main() -> int:
    try:
        from playwright.sync_api import sync_playwright
    except Exception as exc:  # pragma: no cover
        raise SystemExit(f"playwright unavailable: {exc}") from exc

    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default=DEFAULT_URL)
    args = parser.parse_args()
    target_url = args.url.split("#", 1)[0] + "#control"

    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True)
        page = browser.new_page(viewport={"width": 1600, "height": 1200})
        page.goto(target_url)
        page.wait_for_load_state("networkidle")

        realtime_toggle = page.locator("#realtime-follow")
        apply_button = page.locator("#apply-control")
        turntable_slider = page.locator("#turntable-angle")
        turntable_value = page.locator("#turntable-value")
        control_state = page.locator("#control-state")
        history = page.locator("#control-history")

        turntable_slider.evaluate(
            "(el) => { el.value = '90'; el.dispatchEvent(new Event('input', { bubbles: true })); }"
        )
        assert turntable_value.input_value() == "90"
        assert "尚未发送" in (control_state.text_content() or "")

        realtime_toggle.locator("..").click()
        turntable_slider.evaluate(
            "(el) => { el.value = '120'; el.dispatchEvent(new Event('input', { bubbles: true })); }"
        )
        page.wait_for_timeout(1000)
        assert "已发送" in (control_state.text_content() or "")

        apply_button.click()
        page.wait_for_timeout(300)
        assert len(history.text_content() or "") > 0

        browser.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
