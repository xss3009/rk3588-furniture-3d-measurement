from __future__ import annotations

import unittest
from pathlib import Path
from urllib.parse import unquote, urlparse

from playwright.sync_api import Browser, Page, Playwright, sync_playwright


DASHBOARD_ROOT = Path(__file__).resolve().parents[1]
STATIC_ROOT = DASHBOARD_ROOT / "static"
INDEX_URI = (DASHBOARD_ROOT / "static" / "index.html").as_uri()
CONTROL_URI = (DASHBOARD_ROOT / "static" / "control.html").as_uri()
CONTROL_HASH_URI = f"{INDEX_URI}#control"
MSH_HASH_URI = f"{INDEX_URI}#msh"
LIVE_INDEX_URI = "http://dashboard.test/index.html"
VIEWPORTS = (
    (3840, 2160),
    (2560, 1440),
    (1920, 1080),
    (1440, 900),
    (1366, 768),
    (1024, 768),
    (768, 1024),
    (390, 844),
    (375, 667),
    (320, 568),
)

SHORT_VIEWPORTS = (
    (1366, 480),
    (1024, 480),
    (507, 320),
)

SAMPLE_RESULTS = {
    "ok": True,
    "count": 2,
    "ready_count": 1,
    "root": "/home/xss/captures/very-long-results-directory-name",
    "updated_at": "2026-07-13 16:40:00",
    "results": [
        {
            "status": "ready",
            "session_id": (
                "capture_20260713_164000_extremely_long_unbroken_session_identifier_"
                "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789"
            ),
            "created_at": "2026-07-13 16:40:00",
            "ply_available": True,
            "measurement_available": False,
            "measurement_reason": (
                "foreground_segmentation_pending_with_a_very_long_unbroken_"
                "diagnostic_token_ABCDEFGHIJKLMNOPQRSTUVWXYZ"
            ),
            "warp_available": False,
            "warp_reason": "not_available_until_four_valid_frames_are_merged",
            "captures": 4,
            "angles_deg": [0.2, 89.7, 180.1, 269.8],
            "angles_available": True,
            "angle_source": "actual_angle_deg",
            "angles_reason": "",
            "size_mm": [1234.5, 678.9, 45.6],
            "warp_mm": None,
            "session_dir": (
                "/home/xss/captures/2026/07/13/a_very_long_unbroken_session_"
                "directory_ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789"
            ),
        },
        {
            "status": "failed",
            "session_id": "failed_session_with_long_name_ABCDEFGHIJKLMNOPQRSTUVWXYZ",
            "created_at": "2026-07-13 16:39:00",
            "ply_available": False,
            "ply_reason": "missing",
            "measurement_available": False,
            "measurement_reason": "missing",
            "warp_available": False,
            "warp_reason": "missing",
            "captures": 0,
            "angles_deg": [],
            "angles_available": False,
            "angles_reason": "legacy_session_angles_missing",
            "size_mm": None,
            "warp_mm": None,
            "error": (
                "A long error message used to verify that failure details wrap "
                "without escaping the result card."
            ),
        },
    ],
}

MANY_RESULTS = {
    **SAMPLE_RESULTS,
    "count": 20,
    "ready_count": 20,
    "results": [
        {
            **SAMPLE_RESULTS["results"][0],
            "session_id": f"capture_{index:02d}_ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789",
        }
        for index in range(20)
    ],
}

LAYOUT_AUDIT = r"""
(mode) => {
  const problems = [];
  const visible = (el) => {
    if (!el) return false;
    const style = getComputedStyle(el);
    const rect = el.getBoundingClientRect();
    return style.display !== "none"
      && style.visibility !== "hidden"
      && Number(style.opacity) !== 0
      && rect.width > 0.5
      && rect.height > 0.5;
  };
  const label = (el) => {
    const id = el.id ? `#${el.id}` : "";
    const classes = [...el.classList].slice(0, 3).map((name) => `.${name}`).join("");
    const text = (el.textContent || "").trim().replace(/\s+/g, " ").slice(0, 32);
    return `${el.tagName.toLowerCase()}${id}${classes}${text ? `[${text}]` : ""}`;
  };
  const intersection = (a, b) => {
    const width = Math.min(a.right, b.right) - Math.max(a.left, b.left);
    const height = Math.min(a.bottom, b.bottom) - Math.max(a.top, b.top);
    return width > 0.75 && height > 0.75;
  };
  const root = document.documentElement;

  if (root.scrollWidth > root.clientWidth + 1) {
    problems.push(`document horizontal overflow: ${root.scrollWidth}>${root.clientWidth}`);
  }

  for (const button of document.querySelectorAll("button")) {
    if (!visible(button)) continue;
    if (button.scrollWidth > button.clientWidth + 1 || button.scrollHeight > button.clientHeight + 1) {
      problems.push(
        `button content clipped: ${label(button)} `
        + `${button.scrollWidth}x${button.scrollHeight}>${button.clientWidth}x${button.clientHeight}`,
      );
    }
  }

  const gridSelectors = [
    ".focus-grid",
    ".motion-control-grid",
    ".motion-flow-bar",
    ".preset-grid",
    ".preset-stack",
    ".preset-group",
    ".height-actions",
    ".height-action-row",
    ".console-grid",
    ".msh-board",
    ".msh-command-row",
    ".msh-quick",
    ".results-summary",
    ".result-measures",
    ".settings-board",
    ".result-card-head",
    ".result-card-actions",
  ];
  for (const selector of gridSelectors) {
    for (const grid of document.querySelectorAll(selector)) {
      if (!visible(grid)) continue;
      const children = [...grid.children].filter((child) => {
        const position = getComputedStyle(child).position;
        return visible(child) && position !== "absolute" && position !== "fixed";
      });
      for (let index = 0; index < children.length; index += 1) {
        const first = children[index];
        const firstRect = first.getBoundingClientRect();
        for (let next = index + 1; next < children.length; next += 1) {
          const second = children[next];
          if (intersection(firstRect, second.getBoundingClientRect())) {
            problems.push(
              `grid children overlap in ${selector}: ${label(first)} <> ${label(second)}`,
            );
          }
        }
      }
    }
  }

  const clippedContainerSelectors = [
    ".focus-panel",
    ".focus-motion-control",
    ".motion-control-grid",
    ".motion-control-card",
    ".msh-side-panel",
    ".msh-board",
    ".msh-card",
    ".console-card",
    ".log-panel",
    ".results-board",
    ".results-timeline",
    ".result-card",
    ".settings-card",
    ".app-modal-panel",
  ];
  for (const selector of clippedContainerSelectors) {
    for (const container of document.querySelectorAll(selector)) {
      if (!visible(container)) continue;
      const style = getComputedStyle(container);
      if (["hidden", "clip"].includes(style.overflowX)
          && container.scrollWidth > container.clientWidth + 1) {
        problems.push(
          `hidden horizontal clipping: ${label(container)} `
          + `${container.scrollWidth}>${container.clientWidth}`,
        );
      }
      if (["hidden", "clip"].includes(style.overflowY)
          && container.scrollHeight > container.clientHeight + 1) {
        problems.push(
          `hidden vertical clipping: ${label(container)} `
          + `${container.scrollHeight}>${container.clientHeight}`,
        );
      }
    }
  }

  for (const element of document.querySelectorAll(
    ".event-message, .result-card-head strong, .result-meta span, .kv dd, .panel-head h2",
  )) {
    if (!visible(element)) continue;
    const style = getComputedStyle(element);
    if (element.scrollWidth > element.clientWidth + 1
        && !["auto", "scroll"].includes(style.overflowX)) {
      problems.push(
        `text horizontal overflow: ${label(element)} ${element.scrollWidth}>${element.clientWidth}`,
      );
    }
  }

  const equalHeightSelectors = [
    ".turntable-card .preset-grid",
    ".gimbal-card .preset-group",
    ".height-action-row",
    ".motion-flow-bar",
    ".control-toolbar-actions",
    ".result-card-actions",
  ];
  for (const selector of equalHeightSelectors) {
    for (const group of document.querySelectorAll(selector)) {
      if (!visible(group)) continue;
      const heights = [...group.querySelectorAll(":scope > button")]
        .filter(visible)
        .map((button) => button.getBoundingClientRect().height);
      if (heights.length > 1 && Math.max(...heights) - Math.min(...heights) > 0.5) {
        problems.push(`inconsistent button heights in ${selector}: ${heights.join(",")}`);
      }
    }
  }

  if (mode === "status") {
    const card = document.querySelector(".turntable-card");
    const presets = card?.querySelector(".preset-grid");
    const buttons = presets ? [...presets.querySelectorAll("button")] : [];
    const motionGrid = document.querySelector(".motion-control-grid");
    const flow = document.querySelector(".motion-flow-bar");
    if (!card || !presets || buttons.length !== 7) {
      problems.push("turntable controls are incomplete");
    } else {
      const cardRect = card.getBoundingClientRect();
      const presetRect = presets.getBoundingClientRect();
      const lastButtonRect = buttons.at(-1).getBoundingClientRect();
      if (presets.scrollHeight > presets.clientHeight + 1) {
        problems.push(
          `turntable preset grid overflows vertically: ${presets.scrollHeight}>${presets.clientHeight}`,
        );
      }
      if (presetRect.bottom > cardRect.bottom + 1 || lastButtonRect.bottom > cardRect.bottom + 1) {
        problems.push("turntable action rows escape the card");
      }
    }
    if (motionGrid && flow
        && motionGrid.getBoundingClientRect().bottom > flow.getBoundingClientRect().top + 1) {
      problems.push("motion cards overlap the following action row");
    }
  }

  return [...new Set(problems)];
}
"""

MOBILE_TOGGLE_COLLISIONS = r"""
() => {
  const topbar = document.querySelector(".topbar");
  const topbarBottom = topbar?.getBoundingClientRect().bottom || 0;
  const visible = (el) => {
    const style = getComputedStyle(el);
    const rect = el.getBoundingClientRect();
    return style.display !== "none"
      && style.visibility !== "hidden"
      && Number(style.opacity) !== 0
      && rect.width > 0.5
      && rect.height > 0.5
      && rect.right > 0
      && rect.bottom > 0
      && rect.left < innerWidth
      && rect.top < innerHeight;
  };
  const intersects = (a, b) => (
    Math.min(a.right, b.right) - Math.max(a.left, b.left) > 0.75
    && Math.min(a.bottom, b.bottom) - Math.max(a.top, b.top) > 0.75
  );
  const toggles = [...document.querySelectorAll("#sidebar-toggle, #mobile-sidebar-toggle")]
    .filter(visible);
  const controls = [...document.querySelectorAll("button, input, select, textarea")]
    .filter((element) => {
      if (!visible(element) || toggles.includes(element)) return false;
      if (element.closest(".sidebar") || element.closest(".topbar")) return false;
      return element.getBoundingClientRect().top >= topbarBottom - 0.5;
    });
  const collisions = [];
  for (const toggle of toggles) {
    const toggleRect = toggle.getBoundingClientRect();
    for (const control of controls) {
      if (intersects(toggleRect, control.getBoundingClientRect())) {
        collisions.push(
          `${toggle.id} overlaps ${control.id || control.textContent.trim().slice(0, 24)}`,
        );
      }
    }
  }
  return collisions;
}
"""

ACCESSIBILITY_AUDIT = r"""
() => {
  const problems = [];
  const accessibleName = (element) => {
    const ariaLabel = element.getAttribute("aria-label")?.trim();
    if (ariaLabel) return ariaLabel;
    const labelledBy = element.getAttribute("aria-labelledby");
    if (labelledBy) {
      const text = labelledBy.split(/\s+/)
        .map((id) => document.getElementById(id)?.textContent?.trim() || "")
        .filter(Boolean)
        .join(" ");
      if (text) return text;
    }
    const labels = [...(element.labels || [])]
      .map((label) => label.textContent?.trim() || "")
      .filter(Boolean)
      .join(" ");
    return labels;
  };

  const names = new Map();
  for (const input of document.querySelectorAll("input:not([type='hidden'])")) {
    const name = accessibleName(input);
    if (!name) {
      problems.push(`input #${input.id || "(missing-id)"} has no explicit accessible name`);
      continue;
    }
    if (names.has(name)) {
      problems.push(`input accessible name is not unique: ${name}`);
    }
    names.set(name, input.id);
  }

  for (const tablist of document.querySelectorAll("[role='tablist']")) {
    const tabs = [...tablist.querySelectorAll(":scope > button")];
    const selected = tabs.filter((tab) => tab.getAttribute("aria-selected") === "true");
    if (selected.length !== 1) problems.push("tablist must have exactly one selected tab");
    for (const tab of tabs) {
      if (tab.getAttribute("role") !== "tab") problems.push(`tab ${tab.id || tab.textContent.trim()} has no tab role`);
      const controls = tab.getAttribute("aria-controls");
      const panel = controls ? document.getElementById(controls) : null;
      if (!panel || panel.getAttribute("role") !== "tabpanel") {
        problems.push(`tab ${tab.id || tab.textContent.trim()} has no valid tabpanel`);
      }
      const active = tab.getAttribute("aria-selected") === "true";
      if (tab.tabIndex !== (active ? 0 : -1)) problems.push(`tab ${tab.id || tab.textContent.trim()} has wrong tabindex`);
    }
  }

  for (const group of document.querySelectorAll("[role='radiogroup']")) {
    const radios = [...group.querySelectorAll(":scope > button")];
    const checked = radios.filter((radio) => radio.getAttribute("aria-checked") === "true");
    if (checked.length !== 1) problems.push(`${group.getAttribute("aria-label")} must have exactly one checked radio`);
    for (const radio of radios) {
      if (radio.getAttribute("role") !== "radio") problems.push(`${radio.textContent.trim()} has no radio role`);
      const active = radio.getAttribute("aria-checked") === "true";
      if (radio.tabIndex !== (active ? 0 : -1)) problems.push(`${radio.textContent.trim()} radio has wrong tabindex`);
    }
  }

  const sidebar = document.getElementById("sidebar");
  if (document.body.classList.contains("sidebar-collapsed")) {
    if (!sidebar?.inert) problems.push("collapsed sidebar is not inert");
    if (sidebar?.getAttribute("aria-hidden") !== "true") problems.push("collapsed sidebar is not aria-hidden");
  }
  return problems;
}
"""

LONG_STATUS_AUDIT = r"""
() => {
  const longChinese = "\u8d85\u957f\u72b6\u6001\u8bf4\u660e".repeat(80);
  const longPath = "/home/xss/" + "continuous_path_segment_".repeat(40);
  for (const id of ["host", "ips", "crop-rule", "camera", "rgb-mode", "depth-mode"]) {
    const element = document.getElementById(id);
    if (element) element.textContent = ["ips", "crop-rule"].includes(id) ? longPath : longChinese;
  }
  renderEvents([{time: "2026-07-13T17:00:00+08:00", level: "warn", message: longChinese + longPath}]);
  const axisStatus = document.querySelector(".motion-axis-card-head span");
  if (axisStatus) axisStatus.textContent = longChinese;

  const selectors = [
    ".console-card",
    ".axis-list",
    ".motion-text-status",
    ".motion-axis-card",
    ".motion-axis-card-head",
    ".panel-head",
    ".log-panel",
  ];
  const problems = [];
  for (const selector of selectors) {
    for (const element of document.querySelectorAll(selector)) {
      if (element.scrollWidth > element.clientWidth + 1) {
        problems.push(`${selector} ${element.scrollWidth}>${element.clientWidth}`);
      }
    }
  }
  if (document.documentElement.scrollWidth > document.documentElement.clientWidth + 1) {
    problems.push(`document ${document.documentElement.scrollWidth}>${document.documentElement.clientWidth}`);
  }
  return problems;
}
"""


class DashboardLayoutPlaywrightTests(unittest.TestCase):
    playwright: Playwright
    browser: Browser

    @classmethod
    def setUpClass(cls) -> None:
        cls.playwright = sync_playwright().start()
        cls.browser = cls.playwright.chromium.launch(headless=True)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.browser.close()
        cls.playwright.stop()

    def setUp(self) -> None:
        self.external_requests: list[str] = []

    def tearDown(self) -> None:
        self.assertEqual(
            [],
            self.external_requests,
            "dashboard attempted external requests: " + " | ".join(self.external_requests),
        )

    def guard_external_requests(self, page: Page) -> None:
        def guard(route) -> None:
            parsed = urlparse(route.request.url)
            if parsed.scheme in {"http", "https"} and parsed.hostname != "dashboard.test":
                self.external_requests.append(route.request.url)
                route.abort()
                return
            route.fallback()

        page.route("**/*", guard)

    def open_page(self, width: int, height: int) -> Page:
        page = self.browser.new_page(viewport={"width": width, "height": height})
        self.guard_external_requests(page)
        page.goto(INDEX_URI, wait_until="networkidle")
        page.wait_for_timeout(100)
        if width < 820:
            body_class = page.locator("body").get_attribute("class") or ""
            self.assertIn("sidebar-collapsed", body_class, f"{width}px must load with a collapsed sidebar")
        return page

    def open_live_page(self, width: int, height: int) -> Page:
        page = self.browser.new_page(viewport={"width": width, "height": height})
        self.guard_external_requests(page)

        def serve_route(route) -> None:
            parsed = urlparse(route.request.url)
            if parsed.path.startswith("/api/"):
                body = '{"ok":true,"results":[]}' if parsed.path == "/api/results" else "{}"
                route.fulfill(status=200, content_type="application/json", body=body)
                return
            relative = unquote(parsed.path.lstrip("/") or "index.html")
            target = (STATIC_ROOT / relative).resolve()
            try:
                target.relative_to(STATIC_ROOT.resolve())
            except ValueError:
                route.abort()
                return
            if not target.is_file():
                route.fulfill(status=404, body="not found")
                return
            route.fulfill(path=str(target))

        page.route("http://dashboard.test/**", serve_route)
        page.goto(LIVE_INDEX_URI, wait_until="networkidle")
        page.wait_for_timeout(100)
        return page

    def assert_layout(self, page: Page, viewport: str, mode: str) -> None:
        problems = page.evaluate(LAYOUT_AUDIT, mode)
        self.assertEqual([], problems, f"{viewport} {mode}: " + " | ".join(problems))

    def assert_active_shell(self, page: Page, selector: str, viewport: str) -> None:
        state = page.locator(selector).evaluate(
            """(shell) => {
              const blockers = [];
              for (let node = shell; node; node = node.parentElement) {
                const style = getComputedStyle(node);
                if (style.display === 'none') blockers.push(`${node.id || node.tagName}:display-none`);
                if (style.visibility === 'hidden') blockers.push(`${node.id || node.tagName}:visibility-hidden`);
                if (Number(style.opacity) === 0) blockers.push(`${node.id || node.tagName}:opacity-zero`);
                if (node.hidden) blockers.push(`${node.id || node.tagName}:hidden`);
                if (node.inert) blockers.push(`${node.id || node.tagName}:inert`);
              }
              const rect = shell.getBoundingClientRect();
              return {
                blockers,
                width: rect.width,
                height: rect.height,
                intersectsViewport: rect.right > 0 && rect.left < innerWidth
                  && rect.bottom > 0 && rect.top < innerHeight,
              };
            }"""
        )
        self.assertEqual([], state["blockers"], f"{viewport} {selector}: {state['blockers']}")
        self.assertGreater(state["width"], 1, f"{viewport} {selector}: zero width")
        self.assertGreater(state["height"], 1, f"{viewport} {selector}: zero height")
        self.assertTrue(state["intersectsViewport"], f"{viewport} {selector}: outside viewport")

    def assert_mobile_toggle_never_covers_controls(
        self,
        page: Page,
        viewport: str,
        mode: str,
    ) -> None:
        scroll_state = page.evaluate(
            """() => {
              const shell = document.querySelector('.app-shell');
              const shellStyle = shell ? getComputedStyle(shell) : null;
              const useShell = Boolean(shell && ['auto', 'scroll'].includes(shellStyle.overflowY));
              return {
                useShell,
                scrollHeight: useShell ? shell.scrollHeight : document.documentElement.scrollHeight,
              };
            }"""
        )
        scroll_height = scroll_state["scrollHeight"]
        step = max(180, page.viewport_size["height"] // 3)
        for position in range(0, scroll_height + step, step):
            page.evaluate(
                """({top, useShell}) => {
                  if (useShell) {
                    document.querySelector('.app-shell').scrollTo({ top, left: 0, behavior: 'auto' });
                  } else {
                    window.scrollTo({ top, left: 0, behavior: 'auto' });
                  }
                }""",
                {"top": position, "useShell": scroll_state["useShell"]},
            )
            page.wait_for_timeout(18)
            collisions = page.evaluate(MOBILE_TOGGLE_COLLISIONS)
            self.assertEqual(
                [],
                collisions,
                f"{viewport} {mode} at scrollY={position}: " + " | ".join(collisions),
            )

    def assert_mobile_drawer_reopens(self, page: Page, viewport: str) -> None:
        mobile_toggle = page.locator("#mobile-sidebar-toggle")
        self.assertTrue(mobile_toggle.is_visible(), f"{viewport}: mobile menu toggle is hidden")
        mobile_toggle.click()
        page.wait_for_timeout(220)
        body_class = page.locator("body").get_attribute("class") or ""
        self.assertIn("sidebar-open", body_class, f"{viewport}: drawer did not reopen")
        page.locator("#sidebar-toggle").click()
        page.wait_for_timeout(220)
        body_class = page.locator("body").get_attribute("class") or ""
        self.assertIn("sidebar-collapsed", body_class, f"{viewport}: drawer did not close again")

    def assert_mobile_buttons_are_touch_sized(self, page: Page, viewport: str) -> None:
        undersized = page.evaluate(
            """() => [...document.querySelectorAll("button")]
              .filter((button) => {
                const style = getComputedStyle(button);
                const rect = button.getBoundingClientRect();
                return style.display !== "none"
                  && style.visibility !== "hidden"
                  && rect.width > 0
                  && rect.height > 0
                  && !button.closest("[inert]")
                  && (rect.width < 43.5 || rect.height < 43.5);
              })
              .map((button) => {
                const rect = button.getBoundingClientRect();
                return `${button.id || button.textContent.trim().slice(0, 24)}:${rect.width}x${rect.height}`;
              })"""
        )
        self.assertEqual([], undersized, f"{viewport}: undersized buttons: " + " | ".join(undersized))

    def assert_keyboard_order_matches_focus_grid(self, page: Page, viewport: str) -> None:
        page.evaluate("() => document.activeElement?.blur()")
        areas = []
        for _ in range(80):
            page.keyboard.press("Tab")
            state = page.evaluate(
                """() => {
                  const active = document.activeElement;
                  const grid = active?.closest(".focus-grid");
                  const directChild = grid ? [...grid.children].find((child) => child.contains(active)) : null;
                  return {
                    area: directChild ? getComputedStyle(directChild).gridArea : "",
                    insideHiddenSidebar: Boolean(active?.closest("#sidebar[inert]")),
                  };
                }"""
            )
            self.assertFalse(state["insideHiddenSidebar"], f"{viewport}: Tab entered the inert sidebar")
            area = state["area"]
            if area and area not in areas:
                areas.append(area)
            if areas[-3:] == ["capture", "motion", "msh"]:
                break
        self.assertEqual(["capture", "motion", "msh"], areas, f"{viewport}: focus-grid tab order is {areas}")

    def test_sidebar_and_accessibility_contracts(self) -> None:
        for width, height in VIEWPORTS:
            viewport = f"{width}x{height}"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, height)
                try:
                    compact_layout = page.locator("html").evaluate(
                        "(root) => root.classList.contains('ui-scale-compact')"
                    )
                    if width >= 820 and not compact_layout:
                        page.locator("#sidebar-toggle").click()
                        page.wait_for_timeout(220)
                        self.assertTrue(page.locator("#mobile-sidebar-toggle").is_visible())
                    problems = page.evaluate(ACCESSIBILITY_AUDIT)
                    self.assertEqual([], problems, f"{viewport}: " + " | ".join(problems))
                    self.assert_keyboard_order_matches_focus_grid(page, viewport)
                finally:
                    page.close()

    def test_mobile_sidebar_is_safe_before_javascript_runs(self) -> None:
        context = self.browser.new_context(
            viewport={"width": 390, "height": 844},
            java_script_enabled=False,
        )
        page = context.new_page()
        self.guard_external_requests(page)
        try:
            page.goto(INDEX_URI, wait_until="domcontentloaded")
            self.assertIn("sidebar-collapsed", page.locator("body").get_attribute("class") or "")
            self.assertEqual("true", page.locator("#sidebar").get_attribute("aria-hidden"))
            self.assertTrue(page.locator("#sidebar").evaluate("(sidebar) => sidebar.inert"))
        finally:
            context.close()

    def test_mobile_title_does_not_overlap_the_sidebar_toggle(self) -> None:
        for width in (320, 375, 390):
            viewport = f"{width}x844"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, 844)
                try:
                    geometry = page.evaluate(
                        """() => {
                          const title = document.querySelector('.topbar-title h1');
                          const toggle = document.querySelector('#mobile-sidebar-toggle');
                          const topbar = document.querySelector('.topbar');
                          const titleRect = title.getBoundingClientRect();
                          const toggleRect = toggle.getBoundingClientRect();
                          const topbarRect = topbar.getBoundingClientRect();
                          return {
                            titleRight: titleRect.right,
                            toggleLeft: toggleRect.left,
                            titleTop: titleRect.top,
                            titleBottom: titleRect.bottom,
                            topbarTop: topbarRect.top,
                            topbarBottom: topbarRect.bottom,
                          };
                        }"""
                    )
                    self.assertLessEqual(
                        geometry["titleRight"],
                        geometry["toggleLeft"] - 6,
                        f"{viewport}: title overlaps the mobile sidebar toggle",
                    )
                    self.assertGreaterEqual(geometry["titleTop"], geometry["topbarTop"] - 1)
                    self.assertLessEqual(geometry["titleBottom"], geometry["topbarBottom"] + 1)
                finally:
                    page.close()

    def test_long_status_text_stays_inside_mobile_cards(self) -> None:
        page = self.open_page(390, 844)
        try:
            camera_text = page.evaluate(
                """() => {
                  const payload = structuredClone(latestStatus);
                  payload.vision.rgb_mode = "无法建立 dmesg 判定窗口，不能可靠判断 USB 恢复；已停止相机自动恢复重试";
                  renderStatus(payload);
                  return document.querySelector("#rgb-mode").textContent;
                }"""
            )
            self.assertIn("无法建立 dmesg 判定窗口", camera_text)
            self.assertIn("不能可靠判断 USB 恢复", camera_text)
            problems = page.evaluate(LONG_STATUS_AUDIT)
            self.assertEqual([], problems, "390x844: " + " | ".join(problems))
        finally:
            page.close()

    def test_settings_fit_desktop_viewport_without_scroll(self) -> None:
        page = self.open_page(1920, 1080)
        try:
            page.evaluate("() => setMode('settings')")
            page.wait_for_timeout(100)
            dimensions = page.evaluate(
                "() => ({innerHeight, scrollHeight: document.documentElement.scrollHeight})"
            )
            self.assertLessEqual(dimensions["scrollHeight"], dimensions["innerHeight"])
        finally:
            page.close()

    def test_roi_is_clamped_to_fitted_image_right_and_bottom_edges(self) -> None:
        page = self.open_page(1920, 1080)
        try:
            geometry = page.evaluate(
                r"""() => {
                  const payload = structuredClone(latestStatus);
                  payload.vision.roi = {
                    visible: true,
                    image_width: 640,
                    image_height: 480,
                    x: 620,
                    y: 470,
                    w: 80,
                    h: 40,
                    confidence: 1,
                    source: 'edge-clamp-regression',
                    projection: {available: false},
                  };
                  renderVisionRoi(payload);
                  const stage = document.querySelector('.vision-stage').getBoundingClientRect();
                  const roi = document.querySelector('#vision-roi').getBoundingClientRect();
                  return {
                    hidden: document.querySelector('#vision-roi').hidden,
                    stage: {left: stage.left, top: stage.top, right: stage.right, bottom: stage.bottom},
                    roi: {left: roi.left, top: roi.top, right: roi.right, bottom: roi.bottom},
                  };
                }"""
            )
            self.assertFalse(geometry["hidden"])
            self.assertGreaterEqual(geometry["roi"]["left"], geometry["stage"]["left"] - 1)
            self.assertGreaterEqual(geometry["roi"]["top"], geometry["stage"]["top"] - 1)
            self.assertLessEqual(geometry["roi"]["right"], geometry["stage"]["right"] + 1)
            self.assertLessEqual(geometry["roi"]["bottom"], geometry["stage"]["bottom"] + 1)
        finally:
            page.close()

    def test_roi_overlay_stays_below_rgb_depth_controls(self) -> None:
        page = self.open_page(1920, 1080)
        try:
            layers = page.evaluate(
                """() => ({
                  roi: Number(getComputedStyle(document.querySelector('#vision-roi')).zIndex),
                  controls: Number(getComputedStyle(document.querySelector('.vision-switch')).zIndex),
                })"""
            )
            self.assertLess(layers["roi"], layers["controls"])
        finally:
            page.close()

    def test_focus_and_console_grids_share_horizontal_edges(self) -> None:
        for width, height in ((1920, 1080), (2560, 1440), (3840, 2160)):
            viewport = f"{width}x{height}"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, height)
                try:
                    edges = page.evaluate(
                        """() => {
                          const focus = document.querySelector('.focus-grid').getBoundingClientRect();
                          const consoleGrid = document.querySelector('.console-grid').getBoundingClientRect();
                          return {
                            focusLeft: focus.left,
                            focusRight: focus.right,
                            consoleLeft: consoleGrid.left,
                            consoleRight: consoleGrid.right,
                          };
                        }"""
                    )
                    self.assertAlmostEqual(
                        edges["focusLeft"], edges["consoleLeft"], delta=1.1,
                        msg=f"{viewport}: left grid edges differ",
                    )
                    self.assertAlmostEqual(
                        edges["focusRight"], edges["consoleRight"], delta=1.1,
                        msg=f"{viewport}: right grid edges differ",
                    )
                finally:
                    page.close()

    def test_2k_and_4k_use_dense_right_msh_layout(self) -> None:
        for width, height in ((2560, 1440), (3840, 2160)):
            viewport = f"{width}x{height}"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, height)
                try:
                    self.assert_active_shell(page, "#status-shell", viewport)
                    geometry = page.evaluate(
                        r"""() => {
                          const rect = (selector) => {
                            const box = document.querySelector(selector)?.getBoundingClientRect();
                            return box ? {
                              left: box.left, top: box.top, right: box.right, bottom: box.bottom,
                              width: box.width, height: box.height,
                            } : null;
                          };
                          return {
                            focus: rect('.focus-grid'),
                            scan: rect('.scan-stage'),
                            quick: rect('.system-quick'),
                            metrics: rect('.focus-metrics'),
                            runtime: rect('.rtthread-runtime'),
                            motion: rect('#motion-control-panel'),
                            msh: rect('#msh-shell'),
                            mshTerminal: rect('#msh-output'),
                            visionCard: rect('.vision-console-card'),
                            visionStack: rect('.console-vision-stack'),
                            mshNote: rect('.console-vision-stack .msh-note'),
                            documentWidth: document.documentElement.scrollWidth,
                            viewportWidth: document.documentElement.clientWidth,
                            scanJustifySelf: getComputedStyle(document.querySelector('.scan-stage')).justifySelf,
                            scanMaxWidth: getComputedStyle(document.querySelector('.scan-stage')).maxWidth,
                            visionObjectFit: getComputedStyle(document.querySelector('#vision-rgb')).objectFit,
                          };
                        }"""
                    )
                    for name in (
                        "focus", "scan", "quick", "metrics", "runtime", "motion",
                        "msh", "mshTerminal", "visionCard", "visionStack", "mshNote",
                    ):
                        self.assertIsNotNone(geometry[name], f"{viewport}: missing {name}")
                    self.assertLessEqual(geometry["documentWidth"], geometry["viewportWidth"] + 1, viewport)
                    top_cards = [geometry[name] for name in ("scan", "quick", "metrics", "runtime")]
                    self.assertLessEqual(
                        max(card["height"] for card in top_cards)
                        - min(card["height"] for card in top_cards),
                        1,
                        f"{viewport}: top focus cards must stretch to the grid row height",
                    )
                    self.assertEqual("stretch", geometry["scanJustifySelf"], viewport)
                    self.assertEqual("none", geometry["scanMaxWidth"], viewport)
                    self.assertAlmostEqual(
                        geometry["scan"]["width"] / geometry["scan"]["height"],
                        4 / 3,
                        delta=0.02,
                        msg=f"{viewport}: RGB stage must preserve the 4:3 source frame",
                    )
                    self.assertEqual("contain", geometry["visionObjectFit"], viewport)
                    for name in ("scan", "quick", "metrics", "runtime", "msh"):
                        self.assertGreaterEqual(geometry[name]["left"], geometry["focus"]["left"] - 1, viewport)
                        self.assertLessEqual(geometry[name]["right"], geometry["focus"]["right"] + 1, viewport)
                    self.assertGreaterEqual(geometry["msh"]["left"], geometry["motion"]["right"] + 6, viewport)
                    self.assertLessEqual(abs(geometry["msh"]["top"] - geometry["scan"]["top"]), 2, viewport)
                    self.assertGreaterEqual(geometry["msh"]["bottom"], geometry["motion"]["bottom"] - 2, viewport)
                    self.assertGreaterEqual(geometry["mshTerminal"]["width"], 360, viewport)
                    self.assertGreaterEqual(geometry["mshTerminal"]["height"], 280, viewport)
                    for name in ("scan", "quick", "metrics", "runtime"):
                        self.assertLessEqual(
                            geometry[name]["height"],
                            height * 0.32,
                            f"{viewport}: {name} consumes too much vertical space",
                        )
                    self.assertGreaterEqual(
                        geometry["mshNote"]["top"], geometry["visionCard"]["bottom"] + 6, viewport
                    )
                    self.assertLessEqual(
                        abs(geometry["mshNote"]["left"] - geometry["visionCard"]["left"]), 1, viewport
                    )
                    self.assertLessEqual(
                        abs(geometry["mshNote"]["right"] - geometry["visionCard"]["right"]), 1, viewport
                    )
                    self.assert_layout(page, viewport, "wide-status")
                finally:
                    page.close()

    def test_2k_and_4k_controls_terminal_and_confirm_modal_scale_discretely(self) -> None:
        expectations = {
            (2560, 1440): {
                "motionHeight": 36,
                "motionFont": 14,
                "mshHeight": 36,
                "mshFont": 13,
                "terminalFont": 15,
                "modalButtonHeight": 40,
                "modalWidthRatio": 0.26,
            },
            (3840, 2160): {
                "motionHeight": 44,
                "motionFont": 16,
                "mshHeight": 44,
                "mshFont": 15,
                "terminalFont": 18,
                "modalButtonHeight": 44,
                "modalWidthRatio": 0.24,
            },
        }
        for (width, height), expected in expectations.items():
            viewport = f"{width}x{height}"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, height)
                try:
                    page.evaluate(
                        """() => {
                          confirmInPage({
                            title: '删除采集结果',
                            message: '此操作不可撤销，请确认。',
                            confirmText: '删除',
                            cancelText: '取消',
                            danger: true,
                          });
                        }"""
                    )
                    page.wait_for_timeout(80)
                    geometry = page.evaluate(
                        """() => {
                          const visible = (element) => {
                            if (!element) return false;
                            const style = getComputedStyle(element);
                            const rect = element.getBoundingClientRect();
                            return style.display !== 'none' && style.visibility !== 'hidden'
                              && Number(style.opacity) !== 0 && rect.width > 0.5 && rect.height > 0.5;
                          };
                          const minimum = (selector, value) => {
                            const values = [...document.querySelectorAll(selector)]
                              .filter(visible)
                              .map((element) => value(element));
                            return values.length ? Math.min(...values) : 0;
                          };
                          const intersects = (first, second) => (
                            Math.min(first.right, second.right) - Math.max(first.left, second.left) > 0.75
                            && Math.min(first.bottom, second.bottom) - Math.max(first.top, second.top) > 0.75
                          );
                          const modal = document.querySelector('.app-modal-panel');
                          const modalRect = modal.getBoundingClientRect();
                          const modalButtons = [...modal.querySelectorAll('button')].filter(visible);
                          const modalOverlaps = [];
                          for (let index = 0; index < modalButtons.length; index += 1) {
                            for (let next = index + 1; next < modalButtons.length; next += 1) {
                              if (intersects(
                                modalButtons[index].getBoundingClientRect(),
                                modalButtons[next].getBoundingClientRect(),
                              )) modalOverlaps.push(`${index}:${next}`);
                            }
                          }
                          return {
                            motionHeight: minimum('#motion-control-panel button', (button) => button.getBoundingClientRect().height),
                            motionFont: minimum('#motion-control-panel button', (button) => parseFloat(getComputedStyle(button).fontSize)),
                            mshHeight: minimum('#msh-shell .msh-quick button', (button) => button.getBoundingClientRect().height),
                            mshFont: minimum('#msh-shell .msh-quick button', (button) => parseFloat(getComputedStyle(button).fontSize)),
                            terminalFont: parseFloat(getComputedStyle(document.querySelector('#msh-output')).fontSize),
                            modalButtonHeight: minimum('.app-modal-panel button', (button) => button.getBoundingClientRect().height),
                            modalWidthRatio: modalRect.width / innerWidth,
                            modalInsideViewport: modalRect.left >= 0 && modalRect.top >= 0
                              && modalRect.right <= innerWidth && modalRect.bottom <= innerHeight,
                            modalOverlaps,
                            horizontalOverflow: document.documentElement.scrollWidth - document.documentElement.clientWidth,
                          };
                        }"""
                    )
                    for key in (
                        "motionHeight", "motionFont", "mshHeight", "mshFont",
                        "terminalFont", "modalButtonHeight", "modalWidthRatio",
                    ):
                        self.assertGreaterEqual(geometry[key], expected[key], f"{viewport}: {key}")
                    self.assertLessEqual(geometry["modalWidthRatio"], 0.34, viewport)
                    self.assertTrue(geometry["modalInsideViewport"], viewport)
                    self.assertEqual([], geometry["modalOverlaps"], viewport)
                    self.assertLessEqual(geometry["horizontalOverflow"], 1, viewport)
                    self.assert_layout(page, viewport, "wide-confirm")
                finally:
                    page.close()

    def test_result_list_is_rendered_in_bounded_pages(self) -> None:
        page = self.open_page(390, 844)
        try:
            page.evaluate(
                "(payload) => { setMode('results'); renderResults(payload); }",
                SAMPLE_RESULTS,
            )
            page.wait_for_timeout(80)
            actual_meta = page.locator(".result-item").nth(0).locator(".result-meta").text_content()
            self.assertIn("角度 0.2° / 89.7° / 180.1° / 269.8°", actual_meta)
            self.assertNotIn("角度 0° / 90° / 180° / 270°", actual_meta)
            unavailable_meta = page.locator(".result-item").nth(1).locator(".result-meta").text_content()
            self.assertIn("角度不可用", unavailable_meta)
            self.assertNotIn("0° / 90° / 180° / 270°", unavailable_meta)

            page.evaluate(
                "(payload) => { setMode('results'); renderResults(payload); }",
                MANY_RESULTS,
            )
            page.wait_for_timeout(100)
            self.assertLessEqual(page.locator(".result-item").count(), 5)
            self.assertTrue(page.locator("#results-pagination").is_visible())
            self.assertEqual("第 1 / 4 页", page.locator("#results-page-status").text_content())
            self.assertLess(page.evaluate("() => document.documentElement.scrollHeight"), 5000)
            page.locator("#results-page-next").click()
            page.wait_for_timeout(80)
            self.assertEqual("第 2 / 4 页", page.locator("#results-page-status").text_content())
            self.assertIn("capture_05_", page.locator(".result-card-head strong").first.text_content())
        finally:
            page.close()

    def test_result_ply_kind_uses_distinct_viewer_labels(self) -> None:
        payload = {
            "ok": True,
            "count": 3,
            "ready_count": 1,
            "results": [
                {
                    "status": "ready",
                    "session_id": "final-session",
                    "ply_available": True,
                    "ply_kind": "final_merged",
                    "captures": 4,
                },
                {
                    "status": "captured",
                    "session_id": "raw-session",
                    "ply_available": True,
                    "ply_kind": "raw_capture",
                    "captures": 1,
                },
                {
                    "status": "unavailable",
                    "session_id": "debug-session",
                    "ply_available": True,
                    "ply_kind": "debug_merged",
                    "captures": 4,
                },
            ],
        }
        page = self.open_page(1440, 900)
        try:
            page.evaluate(
                "(results) => { setMode('results'); renderResults(results); }",
                payload,
            )

            final_card = page.locator("[data-result-ply='final-session']").locator("xpath=ancestor::article")
            raw_card = page.locator("[data-result-ply='raw-session']").locator("xpath=ancestor::article")
            debug_card = page.locator("[data-result-ply='debug-session']").locator("xpath=ancestor::article")

            self.assertEqual("查看 PLY", page.locator("[data-result-ply='final-session']").text_content())
            self.assertIn("结果点云", final_card.locator(".result-meta").text_content())
            self.assertEqual("查看原始帧", page.locator("[data-result-ply='raw-session']").text_content())
            self.assertIn("原始帧点云", raw_card.locator(".result-meta").text_content())
            self.assertNotIn("结果点云", raw_card.text_content())
            self.assertNotIn("查看 PLY", raw_card.text_content())
            self.assertEqual("查看诊断点云", page.locator("[data-result-ply='debug-session']").text_content())
            self.assertIn("诊断点云", debug_card.locator(".result-meta").text_content())
        finally:
            page.close()

    def test_unavailable_result_metrics_do_not_render_placeholder_zeroes(self) -> None:
        payload = {
            "ok": True,
            "count": 2,
            "ready_count": 1,
            "results": [
                {
                    "status": "failed",
                    "session_id": "measurement_unavailable",
                    "measurement_available": False,
                    "measurement_reason": "measurement_contract_unavailable",
                    "warp_available": False,
                    "warp_reason": "measurement_contract_unavailable",
                    "length_mm": 0,
                    "width_mm": 0,
                    "height_mm": 0,
                    "warp_mm": 0,
                },
                {
                    "status": "ready",
                    "session_id": "zero_warp_is_valid",
                    "measurement_available": True,
                    "warp_available": True,
                    "length_mm": 12.3,
                    "width_mm": 4.5,
                    "height_mm": 6.7,
                    "warp_mm": 0,
                },
            ],
        }
        page = self.open_page(390, 844)
        try:
            page.evaluate(
                "(value) => { setMode('results'); renderResults(value); }",
                payload,
            )
            page.wait_for_timeout(80)

            unavailable = page.locator(".result-item").nth(0)
            self.assertEqual(
                ["--", "--", "--", "不可用"],
                unavailable.locator(".result-measures strong").all_text_contents(),
            )
            self.assertEqual(
                "",
                unavailable.locator(".result-measures > div").nth(3).locator("small").text_content(),
            )
            self.assertEqual(
                "失败",
                unavailable.locator(".result-card-actions [data-status]").text_content(),
            )

            available = page.locator(".result-item").nth(1)
            self.assertEqual(
                ["12.3", "4.5", "6.7", "0.000"],
                available.locator(".result-measures strong").all_text_contents(),
            )
            self.assertEqual(
                "mm",
                available.locator(".result-measures > div").nth(3).locator("small").text_content(),
            )
            self.assertEqual(
                "已测量",
                available.locator(".result-card-actions [data-status]").text_content(),
            )
        finally:
            page.close()

    def test_hover_does_not_move_controls(self) -> None:
        page = self.open_page(1920, 1080)
        try:
            page.evaluate("() => setMode('settings')")
            for selector in (".theme-option", ".background-option", ".scale-option"):
                control = page.locator(selector).first
                before = control.bounding_box()
                control.hover()
                after = control.bounding_box()
                self.assertEqual((before["x"], before["y"]), (after["x"], after["y"]), selector)
        finally:
            page.close()

    def test_tabs_and_radios_support_arrow_keys(self) -> None:
        page = self.open_page(1920, 1080)
        try:
            page.locator("#mode-tab-status").focus()
            page.keyboard.press("ArrowRight")
            self.assertEqual("true", page.locator("#mode-tab-results").get_attribute("aria-selected"))
            page.evaluate("() => setMode('status')")
            page.locator("#vision-tab-rgb").focus()
            page.keyboard.press("ArrowRight")
            self.assertEqual("true", page.locator("#vision-tab-depth").get_attribute("aria-selected"))
            page.evaluate("() => setMode('settings')")
            first_theme = page.locator(".theme-option").first
            first_theme.focus()
            page.keyboard.press("ArrowRight")
            self.assertEqual("true", page.locator(".theme-option").nth(1).get_attribute("aria-checked"))
        finally:
            page.close()

    def test_motion_controls_remain_reachable_in_short_viewports_and_ui_scales(self) -> None:
        expected_actions = (
            "turntable-zero",
            "turntable-rel-10",
            "turntable-rel-45",
            "turntable-rel-90",
            "turntable-rel--10",
            "turntable-rel--45",
            "turntable-rel--90",
        )
        cases = [
            *((width, height, 1.0) for width, height in SHORT_VIEWPORTS),
            (1366, 768, 1.25),
            (1366, 768, 1.5),
            (1366, 768, 2.0),
            (1024, 768, 2.0),
            (390, 844, 1.25),
            (390, 844, 1.5),
            (390, 844, 1.75),
            (390, 844, 2.0),
        ]
        for width, height, scale in cases:
            viewport = f"{width}x{height}@{scale:.2f}"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, height)
                try:
                    page.evaluate("(value) => applyScale(value)", scale)
                    page.wait_for_timeout(80)
                    effective_width = width / max(1.0, scale)
                    scale_layout = page.evaluate(
                        r"""() => {
                          const trackCount = (value) => {
                            let depth = 0;
                            let count = value.trim() ? 1 : 0;
                            for (const char of value.trim()) {
                              if (char === '(' || char === '[') depth += 1;
                              else if (char === ')' || char === ']') depth -= 1;
                              else if (/\s/.test(char) && depth === 0) count += 1;
                            }
                            return count;
                          };
                          const root = document.documentElement;
                          const shell = document.querySelector('.app-shell');
                          const sidebar = document.querySelector('#sidebar');
                          const motion = document.querySelector('.motion-control-grid');
                          const gimbalPresets = document.querySelector('.preset-group');
                          const heightButtons = document.querySelector('.height-action-row-up');
                          const motionFlow = document.querySelector('.motion-flow-bar');
                          return {
                            compact: root.classList.contains('ui-scale-compact'),
                            narrow: root.classList.contains('ui-scale-narrow'),
                            tiny: root.classList.contains('ui-scale-tiny'),
                            micro: root.classList.contains('ui-scale-micro'),
                            shellDisplay: getComputedStyle(shell).display,
                            sidebarPosition: getComputedStyle(sidebar).position,
                            motionColumns: trackCount(getComputedStyle(motion).gridTemplateColumns),
                            gimbalPresetColumns: trackCount(getComputedStyle(gimbalPresets).gridTemplateColumns),
                            heightButtonColumns: trackCount(getComputedStyle(heightButtons).gridTemplateColumns),
                            motionFlowColumns: trackCount(getComputedStyle(motionFlow).gridTemplateColumns),
                            collapsed: document.body.classList.contains('sidebar-collapsed'),
                            mobileToggleVisible: getComputedStyle(
                              document.querySelector('#mobile-sidebar-toggle')
                            ).display !== 'none',
                          };
                        }"""
                    )
                    self.assertEqual(effective_width <= 1100, scale_layout["compact"], viewport)
                    self.assertEqual(effective_width <= 620, scale_layout["narrow"], viewport)
                    self.assertEqual(effective_width <= 420, scale_layout["tiny"], viewport)
                    self.assertEqual(effective_width <= 280, scale_layout["micro"], viewport)
                    if scale_layout["compact"]:
                        self.assertEqual("block", scale_layout["shellDisplay"], viewport)
                        self.assertEqual("fixed", scale_layout["sidebarPosition"], viewport)
                        self.assertEqual(1, scale_layout["motionColumns"], viewport)
                        self.assertTrue(scale_layout["collapsed"], viewport)
                        self.assertTrue(scale_layout["mobileToggleVisible"], viewport)
                    if scale_layout["narrow"] and not scale_layout["tiny"]:
                        self.assertEqual(3, scale_layout["gimbalPresetColumns"], viewport)
                        self.assertEqual(2, scale_layout["motionFlowColumns"], viewport)
                    if scale_layout["tiny"]:
                        self.assertEqual(2, scale_layout["gimbalPresetColumns"], viewport)
                    if scale_layout["tiny"] and not scale_layout["micro"]:
                        self.assertEqual(2, scale_layout["heightButtonColumns"], viewport)
                    if scale_layout["micro"]:
                        self.assertEqual(1, scale_layout["heightButtonColumns"], viewport)
                        self.assertEqual(1, scale_layout["motionFlowColumns"], viewport)
                    self.assert_active_shell(page, "#status-shell", viewport)
                    self.assert_layout(page, viewport, "status")
                    page.locator("#motion-control-panel").scroll_into_view_if_needed()
                    page.wait_for_timeout(30)
                    topbar_occlusions = page.evaluate(
                        """() => {
                          const topbar = document.querySelector('.topbar').getBoundingClientRect();
                          if (topbar.bottom <= 0 || topbar.top >= innerHeight) return [];
                          const shell = document.querySelector('.app-shell');
                          const shellStyle = shell ? getComputedStyle(shell) : null;
                          const shellClips = Boolean(
                            shell && ['auto', 'scroll', 'hidden', 'clip'].includes(shellStyle.overflowY)
                          );
                          const shellRect = shellClips ? shell.getBoundingClientRect() : null;
                          return [...document.querySelectorAll('#motion-control-panel button, #motion-control-panel input')]
                            .filter((control) => {
                              const style = getComputedStyle(control);
                              const rect = control.getBoundingClientRect();
                              if (style.display === 'none' || style.visibility === 'hidden') return false;
                              const visibleRect = shellRect ? {
                                left: Math.max(rect.left, shellRect.left),
                                right: Math.min(rect.right, shellRect.right),
                                top: Math.max(rect.top, shellRect.top),
                                bottom: Math.min(rect.bottom, shellRect.bottom),
                              } : rect;
                              if (visibleRect.right <= visibleRect.left || visibleRect.bottom <= visibleRect.top) {
                                return false;
                              }
                              const overlapWidth = Math.min(topbar.right, visibleRect.right)
                                - Math.max(topbar.left, visibleRect.left);
                              const overlapHeight = Math.min(topbar.bottom, visibleRect.bottom)
                                - Math.max(topbar.top, visibleRect.top);
                              return overlapWidth > 1 && overlapHeight > 1;
                            })
                            .map((control) => control.id || control.dataset.action || control.textContent.trim());
                        }"""
                    )
                    self.assertEqual([], topbar_occlusions, f"{viewport}: topbar covers controls")
                    if scale_layout["compact"]:
                        page.locator("#mobile-sidebar-toggle").click()
                        page.wait_for_timeout(230)
                        drawer = page.locator("#sidebar").evaluate(
                            """(sidebar) => {
                              const rect = sidebar.getBoundingClientRect();
                              const viewportWidth = visualViewport?.width || innerWidth;
                              const viewportHeight = visualViewport?.height || innerHeight;
                              return {
                                left: rect.left,
                                top: rect.top,
                                right: rect.right,
                                bottom: rect.bottom,
                                viewportWidth,
                                viewportHeight,
                                scrollable: sidebar.scrollHeight <= sidebar.clientHeight + 1
                                  || getComputedStyle(sidebar).overflowY === 'auto',
                              };
                            }"""
                        )
                        self.assertGreaterEqual(drawer["left"], -1, viewport)
                        self.assertGreaterEqual(drawer["top"], -1, viewport)
                        self.assertLessEqual(drawer["right"], drawer["viewportWidth"] + 1, viewport)
                        self.assertLessEqual(drawer["bottom"], drawer["viewportHeight"] + 1, viewport)
                        self.assertTrue(drawer["scrollable"], viewport)
                        for mode in ("status", "results", "settings"):
                            nav = page.locator(f'#sidebar [data-mode="{mode}"]')
                            nav.scroll_into_view_if_needed()
                            nav_box = nav.bounding_box()
                            self.assertIsNotNone(nav_box, f"{viewport}: missing {mode} nav")
                            self.assertGreaterEqual(nav_box["y"], -1, f"{viewport}: {mode} nav above drawer")
                            self.assertLessEqual(
                                nav_box["y"] + nav_box["height"],
                                drawer["viewportHeight"] + 1,
                                f"{viewport}: {mode} nav below drawer",
                            )
                        page.locator("#sidebar-toggle").click()
                        page.wait_for_timeout(30)
                    card = page.locator(".turntable-card")
                    buttons = card.locator(".preset-grid > button")
                    self.assertEqual(7, buttons.count(), f"{viewport}: incomplete turntable controls")
                    self.assertEqual(
                        list(expected_actions),
                        buttons.evaluate_all("items => items.map((item) => item.dataset.action)"),
                    )
                    for action in expected_actions:
                        button = page.locator(f'[data-action="{action}"]')
                        button.scroll_into_view_if_needed()
                        page.wait_for_timeout(20)
                        hit = button.evaluate(
                            """(element) => {
                              const rect = element.getBoundingClientRect();
                              const viewportWidth = visualViewport?.width || innerWidth;
                              const viewportHeight = visualViewport?.height || innerHeight;
                              const topbar = document.querySelector('.topbar').getBoundingClientRect();
                              const visibleTop = topbar.bottom > 0 && topbar.top < viewportHeight
                                ? topbar.bottom : 0;
                              const x = rect.left + rect.width / 2;
                              const y = rect.top + rect.height / 2;
                              const target = document.elementFromPoint(x, y);
                              return {
                                insideViewport: rect.left >= -1 && rect.right <= viewportWidth + 1
                                  && rect.top >= visibleTop - 1 && rect.bottom <= viewportHeight + 1,
                                hit: element === target || element.contains(target),
                              };
                            }"""
                        )
                        self.assertTrue(hit["insideViewport"], f"{viewport}: {action} is unreachable")
                        self.assertTrue(hit["hit"], f"{viewport}: {action} is covered by another element")

                    page.evaluate(
                        "(payload) => { setMode('results'); renderResults(payload); }",
                        SAMPLE_RESULTS,
                    )
                    page.wait_for_timeout(80)
                    self.assert_active_shell(page, "#results-shell", viewport)
                    self.assert_layout(page, viewport, "results-scaled")
                    page.locator(".result-delete").first.click()
                    page.locator(".app-modal.is-open").wait_for()
                    self.assert_active_shell(page, ".app-modal.is-open", viewport)
                    self.assert_layout(page, viewport, "result-modal-scaled")
                    page.locator(".app-modal-close").click()

                    page.evaluate("() => setMode('settings')")
                    page.wait_for_timeout(80)
                    self.assert_active_shell(page, "#settings-shell", viewport)
                    self.assert_layout(page, viewport, "settings-scaled")
                    settings_columns = page.locator(".settings-board").evaluate(
                        r"""(board) => {
                          const value = getComputedStyle(board).gridTemplateColumns.trim();
                          let depth = 0;
                          let count = value ? 1 : 0;
                          for (const char of value) {
                            if (char === '(' || char === '[') depth += 1;
                            else if (char === ')' || char === ']') depth -= 1;
                            else if (/\s/.test(char) && depth === 0) count += 1;
                          }
                          return count;
                        }"""
                    )
                    if scale_layout["compact"]:
                        self.assertEqual(1, settings_columns, viewport)

                    page.evaluate("() => setMode('msh')")
                    page.wait_for_timeout(80)
                    self.assert_active_shell(page, "#msh-shell", viewport)
                    self.assert_layout(page, viewport, "msh-scaled")
                finally:
                    page.close()

    def test_scale_is_bounded_to_supported_range_and_persists_safely(self) -> None:
        page = self.open_page(390, 844)
        try:
            page.evaluate("() => applyScale(10)")
            state = page.evaluate(
                """() => ({
                  zoom: Number(document.body.style.zoom),
                  stored: Number(localStorage.getItem('rtpa.dashboard.scale')),
                  sliderValue: Number(document.querySelector('#scale-slider').value),
                  sliderMax: Number(document.querySelector('#scale-slider').max),
                  label: document.querySelector('#active-scale-label').textContent,
                })"""
            )
            self.assertEqual(
                {"zoom": 2, "stored": 2, "sliderValue": 200, "sliderMax": 200, "label": "200%"},
                state,
            )
            page.reload(wait_until="networkidle")
            page.wait_for_timeout(80)
            self.assertEqual(2, page.evaluate("() => Number(document.body.style.zoom)"))
            self.assertEqual("200", page.locator("#scale-slider").input_value())
            page.evaluate("() => applyScale(1)")
        finally:
            page.close()

    def test_modal_focus_is_contained_and_restored(self) -> None:
        for width, height in ((390, 844), (375, 667), (320, 568)):
            viewport = f"{width}x{height}"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, height)
                try:
                    page.evaluate(
                        "(payload) => { setMode('results'); renderResults(payload); }",
                        SAMPLE_RESULTS,
                    )
                    trigger = page.locator(".result-delete").first
                    trigger.focus()
                    trigger.click()
                    modal = page.locator(".app-modal.is-open")
                    modal.wait_for(state="visible")
                    page.wait_for_function(
                        "() => document.querySelector('.app-modal.is-open')?.contains(document.activeElement)",
                        timeout=2000,
                    )
                    confirm = page.locator("[data-modal-confirm]")
                    close = page.locator(".app-modal-close")

                    confirm.focus()
                    page.keyboard.press("Tab")
                    close_handle = close.element_handle()
                    page.wait_for_function(
                        "(element) => element === document.activeElement",
                        arg=close_handle,
                        timeout=2000,
                    )
                    close.focus()
                    page.keyboard.press("Shift+Tab")
                    confirm_handle = confirm.element_handle()
                    page.wait_for_function(
                        "(element) => element === document.activeElement",
                        arg=confirm_handle,
                        timeout=2000,
                    )

                    page.keyboard.press("Escape")
                    page.locator(".app-modal").wait_for(state="hidden")
                    trigger_handle = trigger.element_handle()
                    page.wait_for_function(
                        "(element) => element === document.activeElement",
                        arg=trigger_handle,
                        timeout=2000,
                    )
                finally:
                    page.close()

    def test_feedback_msh_limit_and_history_escaping(self) -> None:
        page = self.open_page(1366, 768)
        try:
            feedback = page.locator("#action-feedback")
            self.assertEqual("status", feedback.get_attribute("role"))
            self.assertEqual("polite", feedback.get_attribute("aria-live"))
            self.assertEqual("true", feedback.get_attribute("aria-atomic"))

            page.evaluate("() => appendMshOutput('OLDEST\\n' + 'x'.repeat(140000) + '\\nNEWEST', 'console')")
            output = page.locator("#msh-output").text_content() or ""
            self.assertLessEqual(len(output), 120000)
            self.assertNotIn("OLDEST", output)
            self.assertIn("NEWEST", output)
            self.assertIn("旧日志已裁剪", output)

            payload = '<img id="history-xss" src="bad" onerror="window.__xss=1">'
            page.evaluate(
                """(value) => {
                  window.__xss = 0;
                  const history = document.createElement('ol');
                  history.id = 'control-history';
                  document.body.append(history);
                  renderControl({
                    ...latestStatus,
                    events: [{time: '<time>', message: value}],
                  });
                }""",
                payload,
            )
            self.assertEqual(0, page.locator("#history-xss").count())
            self.assertEqual(0, page.evaluate("() => window.__xss"))
            self.assertIn(payload, page.locator("#control-history").text_content() or "")
        finally:
            page.close()

    def test_control_revision_queues_new_slider_value_during_request(self) -> None:
        page = self.open_live_page(1366, 768)
        try:
            page.evaluate(
                """() => {
                  window.__controlRequests = [];
                  window.__releaseFirstControl = null;
                  postJson = async (_url, payload) => {
                    if (payload?.action !== 'apply-control') {
                      return {ok: true, state: 'completed', results: {}};
                    }
                    window.__controlRequests.push(payload.control);
                    if (window.__controlRequests.length === 1) {
                      await new Promise((resolve) => {
                        window.__releaseFirstControl = resolve;
                      });
                    }
                    return {
                      ok: true,
                      state: 'completed',
                      results: {height: {ok: true, state: 'reached'}},
                    };
                  };
                  refresh = async () => {};
                  const height = document.querySelector('#height-value');
                  height.value = '25';
                  height.dispatchEvent(new Event('input', {bubbles: true}));
                  window.__firstControlPromise = postControl();
                }"""
            )
            page.wait_for_function("() => window.__controlRequests.length === 1")
            page.evaluate(
                """() => {
                  const height = document.querySelector('#height-value');
                  height.value = '50';
                  height.dispatchEvent(new Event('input', {bubbles: true}));
                }"""
            )
            page.wait_for_timeout(500)
            self.assertEqual(1, page.evaluate("() => window.__controlRequests.length"))
            page.evaluate("() => window.__releaseFirstControl()")
            page.wait_for_function("() => window.__controlRequests.length === 2", timeout=3000)
            requests = page.evaluate("() => window.__controlRequests")
            self.assertEqual(2, len(requests), requests)
            self.assertEqual(25, requests[0]["height"])
            self.assertEqual(50, requests[1]["height"])
        finally:
            page.close()

    def test_control_and_msh_routes_focus_the_requested_panel(self) -> None:
        for width, height in ((390, 844), (375, 667), (320, 568)):
            viewport = f"{width}x{height}"
            with self.subTest(viewport=viewport):
                page = self.browser.new_page(viewport={"width": width, "height": height})
                self.guard_external_requests(page)
                try:
                    page.goto(CONTROL_URI, wait_until="networkidle")
                    page.wait_for_timeout(160)
                    self.assertEqual("#control", page.evaluate("() => window.location.hash"))
                    motion = page.locator("#motion-control-panel").bounding_box()
                    topbar = page.locator(".topbar").bounding_box()
                    self.assertIsNotNone(motion)
                    self.assertIsNotNone(topbar)
                    self.assertLess(motion["y"], height)
                    self.assertGreaterEqual(motion["y"], topbar["y"] + topbar["height"] - 1)

                    page.evaluate("() => setMode('msh')")
                    page.wait_for_timeout(100)
                    self.assertEqual("#msh", page.evaluate("() => window.location.hash"))
                    msh = page.locator("#msh-shell").bounding_box()
                    self.assertIsNotNone(msh)
                    self.assertLess(msh["y"], height)
                    self.assertTrue(
                        page.locator("#msh-command").evaluate(
                            "(input) => input === document.activeElement"
                        ),
                        viewport,
                    )
                finally:
                    page.close()

    def test_mobile_deep_links_keep_navigation_visible_clickable_and_clear_of_content(self) -> None:
        routes = (
            (CONTROL_HASH_URI, "#control", "#motion-control-panel", None),
            (CONTROL_URI, "#control", "#motion-control-panel", None),
            (MSH_HASH_URI, "#msh", "#msh-shell", "#msh-command"),
        )
        for uri, expected_hash, panel_selector, input_selector in routes:
            with self.subTest(route=expected_hash, uri=uri):
                page = self.browser.new_page(viewport={"width": 390, "height": 844})
                self.guard_external_requests(page)
                try:
                    page.goto(uri, wait_until="networkidle")
                    page.wait_for_timeout(180)
                    self.assertEqual(expected_hash, page.evaluate("() => window.location.hash"))

                    for scroll_target in (None, "bottom"):
                        if scroll_target == "bottom":
                            page.evaluate(
                                """() => {
                                  const shell = document.querySelector('.app-shell');
                                  const shellStyle = shell ? getComputedStyle(shell) : null;
                                  if (shell && ['auto', 'scroll'].includes(shellStyle.overflowY)) {
                                    shell.scrollTo({ top: shell.scrollHeight, left: 0, behavior: 'auto' });
                                  } else {
                                    window.scrollTo({
                                      top: document.documentElement.scrollHeight,
                                      left: 0,
                                      behavior: 'auto',
                                    });
                                  }
                                }"""
                            )
                            page.wait_for_timeout(80)
                        state = page.evaluate(
                            """({panelSelector, inputSelector}) => {
                              const toggle = document.querySelector('#mobile-sidebar-toggle');
                              const panel = document.querySelector(panelSelector);
                              const input = inputSelector ? document.querySelector(inputSelector) : null;
                              const toggleRect = toggle?.getBoundingClientRect();
                              const panelRect = panel?.getBoundingClientRect();
                              const inputRect = input?.getBoundingClientRect() || null;
                              const intersects = (a, b) => Boolean(a && b
                                && Math.min(a.right, b.right) - Math.max(a.left, b.left) > 0.75
                                && Math.min(a.bottom, b.bottom) - Math.max(a.top, b.top) > 0.75);
                              const centerX = toggleRect ? toggleRect.left + toggleRect.width / 2 : -1;
                              const centerY = toggleRect ? toggleRect.top + toggleRect.height / 2 : -1;
                              const hit = document.elementFromPoint(centerX, centerY);
                              return {
                                visibleInViewport: Boolean(toggleRect
                                  && toggleRect.width >= 44 && toggleRect.height >= 44
                                  && toggleRect.left >= 0 && toggleRect.top >= 0
                                  && toggleRect.right <= innerWidth && toggleRect.bottom <= innerHeight),
                                clickableAtCenter: Boolean(hit && (hit === toggle || toggle.contains(hit))),
                                overlapsPanel: intersects(toggleRect, panelRect),
                                overlapsInput: intersects(toggleRect, inputRect),
                              };
                            }""",
                            {"panelSelector": panel_selector, "inputSelector": input_selector},
                        )
                        self.assertEqual(
                            {
                                "visibleInViewport": True,
                                "clickableAtCenter": True,
                                "overlapsPanel": False,
                                "overlapsInput": False,
                            },
                            state,
                            f"{expected_hash} scroll={scroll_target or 'initial'}",
                        )

                    page.locator("#mobile-sidebar-toggle").click()
                    page.wait_for_timeout(80)
                    self.assertIn("sidebar-open", page.locator("body").get_attribute("class") or "")
                    page.locator("#sidebar-toggle").click()
                finally:
                    page.close()

    def test_mobile_drawer_traps_focus_locks_background_and_restores_trigger(self) -> None:
        for width, height in ((390, 844), (375, 667), (320, 568)):
            viewport = f"{width}x{height}"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, height)
                try:
                    trigger = page.locator("#mobile-sidebar-toggle")
                    trigger.click()
                    page.wait_for_timeout(80)
                    state = page.evaluate(
                        """() => ({
                          drawerOpen: document.body.classList.contains('sidebar-drawer-open'),
                          workspaceInert: document.querySelector('.workspace').inert,
                          topbarInert: document.querySelector('.topbar').inert,
                          focusInside: document.querySelector('#sidebar').contains(document.activeElement),
                        })"""
                    )
                    self.assertEqual(
                        {
                            "drawerOpen": True,
                            "workspaceInert": True,
                            "topbarInert": True,
                            "focusInside": True,
                        },
                        state,
                        viewport,
                    )
                    for _ in range(20):
                        page.keyboard.press("Tab")
                        self.assertTrue(
                            page.locator("#sidebar").evaluate(
                                "(sidebar) => sidebar.contains(document.activeElement)"
                            ),
                            viewport,
                        )

                    page.keyboard.press("Escape")
                    page.wait_for_timeout(40)
                    self.assertFalse(
                        page.locator("body").evaluate(
                            "(body) => body.classList.contains('sidebar-drawer-open')"
                        ),
                        viewport,
                    )
                    self.assertFalse(
                        page.locator(".workspace").evaluate("(workspace) => workspace.inert"),
                        viewport,
                    )
                    self.assertTrue(
                        trigger.evaluate("(button) => button === document.activeElement"),
                        viewport,
                    )

                    trigger.click()
                    page.wait_for_timeout(40)
                    page.locator("#mode-tab-results").click()
                    page.wait_for_timeout(80)
                    self.assertEqual("#results", page.evaluate("() => window.location.hash"), viewport)
                    self.assertTrue(page.locator("#results-shell").is_visible(), viewport)
                    self.assertIn(
                        "sidebar-collapsed",
                        page.locator("body").get_attribute("class") or "",
                        viewport,
                    )
                finally:
                    page.close()

    def test_layout_matrix(self) -> None:
        for width, height in VIEWPORTS:
            viewport = f"{width}x{height}"
            with self.subTest(viewport=viewport):
                page = self.open_page(width, height)
                try:
                    if width <= 820:
                        self.assert_mobile_drawer_reopens(page, viewport)
                    page.evaluate(
                        """() => renderEvents([
                          {
                            time: "2026-07-13 16:40:00.123456+08:00",
                            level: "warn",
                            message: "long_event_token_ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 /home/xss/a/very/long/path/without/convenient/breaks",
                          },
                          {time: "16:39:59", level: "info", message: "short event"},
                        ])"""
                    )
                    self.assert_layout(page, viewport, "status")
                    if width <= 820:
                        self.assert_mobile_buttons_are_touch_sized(page, viewport)
                        self.assert_mobile_toggle_never_covers_controls(page, viewport, "status")

                    page.evaluate(
                        "(payload) => { setMode('results'); renderResults(payload); }",
                        SAMPLE_RESULTS,
                    )
                    page.wait_for_timeout(100)
                    self.assert_layout(page, viewport, "results")
                    if width <= 820:
                        self.assert_mobile_buttons_are_touch_sized(page, viewport)
                        self.assert_mobile_toggle_never_covers_controls(page, viewport, "results")

                    page.locator(".result-delete").first.click()
                    page.wait_for_timeout(60)
                    self.assert_layout(page, viewport, "result-modal")
                    if width <= 820:
                        self.assert_mobile_buttons_are_touch_sized(page, viewport)
                    page.locator(".app-modal-close").click()

                    page.evaluate("() => setMode('settings')")
                    page.wait_for_timeout(100)
                    self.assert_layout(page, viewport, "settings")
                    if width <= 820:
                        self.assert_mobile_buttons_are_touch_sized(page, viewport)
                        self.assert_mobile_toggle_never_covers_controls(page, viewport, "settings")
                finally:
                    page.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
