"""Run the generated site at a project subpath in Chromium with software WebGL."""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import shutil
import tempfile
from threading import Thread
from xml.etree import ElementTree as ET

from playwright.sync_api import expect, sync_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / ".build-pages"


def printing(page, url, cpu, results, prefix):
    """Navigate from the README and verify the project-relative print downloads."""
    locator = page.locator
    guide = url + "printing/"
    expect(locator('article a[href="./printing/"]').first).to_be_visible()
    locator("nav [data-view=printing]").click()
    expect(page).to_have_url(guide)
    expect(locator("nav [aria-current=page]")).to_have_text("3D printing")
    assert locator(".site-header nav a").evaluate_all("links => links.map(a => a.href)") == [
        url, url + "?view=mujoco", url + "?view=clip", guide, url + "readme.html"]
    expect(locator("#fallback" if cpu else "#canvasWrap")).to_be_visible()
    page.evaluate("""async () => Promise.all([...document.images].map(image => {
        image.loading = 'eager'; return image.decode();
    }))""")
    page.screenshot(path=results / (prefix + "printing.png"))
    page.set_viewport_size({"width": 360, "height": 800})
    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
    page.screenshot(path=results / (prefix + "printing-mobile.png"))
    page.set_viewport_size({"width": 1280, "height": 800})

    # Verify the single shared fit plate and the dynamic paths for every build and clearance.
    with page.expect_download() as download:
        locator('#fdm a[download="00-Fit-tests.3mf"]').click()
    assert download.value.path().read_bytes() == (ROOT / "printing/FDM/00-Fit-tests.3mf").read_bytes()
    locator("#frame").select_option("display")
    expect(locator("#gap")).to_be_hidden()
    expect(locator(".printList a")).to_have_attribute("href", "FDM/Common/Display.3mf")
    expect(locator("#steps li")).to_have_count(3)
    for style, count, steps in [("roll", 3, 6), ("straight", 6, 14), ("steer", 7, 20), ("terrain", 10, 30)]:
        locator("#frame").select_option(style)
        expect(locator("#steps li")).to_have_count(steps)
        href = locator(".manualLink").first.evaluate("a => a.href")
        assert href.startswith(guide + "FDM/Manuals/")
        assert (OUT / href.removeprefix(url)).read_bytes().startswith(b"%PDF-")
        for gap in ("0.10", "0.20", "0.30", "0.40", "0.50"):
            locator("#gap").select_option(label=gap)
            files = locator(".printList tr:visible a").evaluate_all("links => links.map(a => a.href)")
            assert len(files) == count
            assert guide + f"FDM/{gap}mm/05-Matte-black.3mf" in files
            assert (guide + f"FDM/{gap}mm/11-Gray.3mf" in files) == (style in ("steer","terrain"))
            for file in files:
                assert file.startswith((guide + "FDM/Common/", guide + f"FDM/{gap}mm/"))
                assert (OUT / file.removeprefix(url)).is_file()
    if not cpu:
        expect(locator("#mechanism")).to_be_visible()
        expect(locator("#feed")).to_be_disabled()
        locator("#deploy").click()
        expect(locator("#pitch")).to_have_value("90")
        locator("#feed").fill("70.1")
        expect(locator("#feedOut")).to_have_text("70.1 mm")
        locator("#rock").fill("7")
        locator("#bogieL").fill("-12")
        locator("#bogieR").fill("12")
        locator("#deploy").click()
        expect(locator("#feed")).to_have_value("0")
        locator("#separate").click()
        expect(locator("#explode")).to_have_value("100")
        locator("#viewFrame").select_option("straight")
        expect(locator("#frame")).to_have_value("straight")
        expect(locator(".angles")).to_be_hidden()
    for href in ["PROMISE-FDM.zip", "FDM/Guide.html", "Resin/PROMISE-1-30-supported.stl",
                 "Ornament/PROMISE-Ornament-Right.3mf"]:
        link = locator(f'a[download][href="{href}"]').first
        assert link.evaluate("a => a.href") == guide + href
        assert (OUT / "printing" / href).stat().st_size > 0
    locator("nav [data-view=docs]").click()
    expect(page).to_have_url(url + "readme.html")


def smoke(page, url, cpu):
    # SwiftShader can take longer than Playwright’s default timeout to drain
    # outstanding frames when navigating away from the full-resolution GLB.
    page.set_default_timeout(90000)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("response", lambda r: errors.append(f"{r.status} {r.url}") if r.status >= 400 else None)
    def console(msg):
        if msg.type == "error":
            print(msg.text)
            if "Shader Error" in msg.text:
                errors.append(msg.text)

    page.on("console", console)
    locator = page.locator

    def ready():
        expect(locator("#loading")).to_be_hidden(timeout=60000)
        assert not errors, errors
        assert ("CPU view" in locator("#stats").inner_text()) == cpu
        expect(locator("#frustums")).not_to_be_checked()
        expect(locator("#frustum-settings")).to_be_hidden()
        expect(locator("#frustum-overlay")).to_be_hidden()
        if cpu:
            # Opaque pixels belong to the rover. A blank canvas with a translucent
            # shadow or grid alone must not pass, even if the controls all work.
            page.wait_for_function("""() => {
                const canvas = document.getElementById('scene');
                const pixels = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data;
                let count = 0;
                for (let i=3; i<pixels.length; i+=4) if (pixels[i] === 255) count++;
                return count > 10000;
            }""", timeout=10000)

    def show_frustums():
        locator("#frustums").check()
        expect(locator("#frustum-value")).to_have_text("0.75 m")
        expect(locator("#frustum-overlay")).to_be_visible()
        # Both lenses have to draw visible lines on the external view.
        page.wait_for_function("""() => {
            const c = document.querySelector('#frustum-overlay');
            const p = c.getContext('2d').getImageData(0,0,c.width,c.height).data;
            let left = 0, right = 0;
            for (let i=0; i<p.length; i+=4) {
                if (p[i+3]<180) continue;
                if (p[i]<130 && p[i+2]>210) left++;
                if (p[i]>210 && p[i+2]<130) right++;
            }
            return left>20 && right>20;
        }""")
        locator("#frustum-depth").fill("7")
        expect(locator("#frustum-value")).to_have_text("7.00 m")
        locator("#fit-frustums").click()
        expect(locator("#angle")).to_have_value("free")

    def hide_frustums():
        locator("#frustums").uncheck()
        expect(locator("#frustum-overlay")).to_be_hidden()
        expect(locator("#frustum-settings")).to_be_hidden()
        locator("#home").click()

    page.goto(url)
    ready()
    urdf = ET.parse(OUT / "promise.urdf")
    joints = [j.get("name") for j in urdf.findall("joint") if j.get("type") != "fixed"]
    assert locator("#groups input[type=range]").evaluate_all("inputs => inputs.map(i => i.id).sort()") == sorted(joints)
    assert locator("#links input").count() == len(urdf.findall("link"))
    results = ROOT / ".build-results"
    results.mkdir(exist_ok=True)
    prefix = "cpu-" if cpu else ""
    page.screenshot(path=results / (prefix + "explorer.png"))
    show_frustums()
    page.screenshot(path=results / (prefix + "explorer-frustums.png"))
    hide_frustums()
    before = locator("#scene").screenshot()

    def value(joint):
        return float(locator("#" + joint + "_joint").input_value())

    for side, direction in [("Left", 1), ("Right", -1)]:
        for angle in (30, 45):
            page.get_by_text(f"{side} {angle}°", exact=True).click()
            inside = "front_" + side.lower() + "_steer"
            assert abs(value(inside) - direction * angle) < .01
            assert value("rear_left_steer") * direction < 0
    page.get_by_text("In place", exact=True).click()
    assert value("front_left_steer") < 0 < value("front_right_steer")
    assert locator("#scene").screenshot() != before
    right = locator("#rocker_right_joint + input")
    right.fill("12")
    right.press("Enter")
    assert abs(value("rocker_left") + 12) < .01
    locator("#reset").click()
    assert value("rocker_right") == value("front_left_steer") == 0
    locator("#frame-tab").click()
    locator("#all").click()
    assert locator("#links input:checked").count() == len(urdf.findall("link"))
    locator("#none").click()
    assert locator("#links input:checked").count() == 0
    locator("#search").fill("os1_lidar")
    locator("#links label:visible input").check()
    expect(locator(".label:visible")).to_have_text("os1_lidar_frame")
    locator("#angle").select_option("top")
    locator("#closer").click()
    locator("#home").click()
    expect(locator("#angle")).to_have_value("iso")
    page.set_viewport_size({"width": 390, "height": 844})
    locator("#joint-tab").click()
    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
    page.screenshot(path=results / (prefix + "mobile.png"))
    page.set_viewport_size({"width": 1280, "height": 800})

    locator("nav [data-view=mujoco]").click()
    ready()

    def wheel_forces():
        # Enabling the overlay after pausing must use the last solved
        # reactions, even after the stereo camera and lidar refreshed.
        toggle = locator("#wheel-forces")
        expect(toggle).not_to_be_checked()
        expect(locator("#force-overlay")).to_be_hidden()
        toggle.check()
        expect(locator("#force-values span")).to_have_count(6)
        page.wait_for_function("""() => {
            const c = document.querySelector('#force-overlay');
            const pixels = c.getContext('2d').getImageData(0,0,c.width,c.height).data;
            for (let i=0; i<pixels.length; i+=4)
                if (pixels[i+1]>230 && pixels[i+2]>190 && pixels[i+3]>200) return true;
            return false;
        }""")
        assert any(int(s.split()[1]) > 0 for s in locator("#force-values span").all_text_contents())
        toggle.uncheck()
        expect(locator("#force-overlay")).to_be_hidden()

    def camera_image():
        # A real image has scene geometry, even with the grid hidden.
        page.wait_for_function("""() => {
            const c = document.getElementById('camera-image');
            const data = c.getContext('2d').getImageData(0,0,c.width,c.height).data;
            let bright = 0;
            for (let i=0; i<data.length; i+=4) if (data[i] > 70 && data[i+3] > 180) bright++;
            return bright > 250;
        }""", timeout=30000)
        return locator("#camera-image").screenshot()

    expect(locator("#fov")).to_have_text("70° HFOV")
    initial_camera = camera_image()
    # Compare sensor pixels directly. The inset's rounded corners and slight
    # transparency also show the external scene, which moves on Fit view.
    frame = locator("#camera-image").evaluate("c => c.toDataURL()")
    show_frustums()
    assert locator("#camera-image").evaluate("c => c.toDataURL()") == frame
    page.screenshot(path=results / (prefix + "mujoco-frustums.png"))
    outline = locator("#frustum-overlay").evaluate("c => c.toDataURL()")
    locator("#feed").click()
    expect(locator("#feed")).to_have_attribute("aria-pressed", "true")
    locator("#feed").click()
    locator("#pitch").fill("25")
    expect(locator("#pitch-value")).to_have_text("25° down")
    assert camera_image() != initial_camera
    assert locator("#frustum-overlay").evaluate("c => c.toDataURL()") != outline
    locator("#pitch").fill("12")
    locator("#camera-on").uncheck()
    expect(locator("#feed")).to_be_hidden()
    expect(locator("#frustum-overlay")).to_be_visible()
    hide_frustums()
    locator("#camera-on").check()
    expect(locator("#feed")).to_be_visible()
    initial_scan = locator("#returns").text_content()
    assert int(initial_scan.split()[0].replace(",", "")) > 10000
    assert float(locator("#speed").get_attribute("max")) >= 1
    page.screenshot(path=results / (prefix + "mujoco.png"))
    locator("#lidar").uncheck()
    expect(locator("#returns")).to_have_text("Off")
    locator("#lidar").check()
    expect(locator("#returns")).to_have_text(initial_scan)
    if cpu:
        # Check that real ground and obstacle returns appear in the fallback renderer.
        page.wait_for_function("""() => {
            const canvas = document.getElementById('scene');
            const pixels = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data;
            let ground = 0, ramp = 0;
            for (let i=0; i<pixels.length; i+=4) {
                if (pixels[i] === 88 && pixels[i+1] === 228 && pixels[i+2] === 218) ground++;
                if (pixels[i] === 255 && pixels[i+1] === 234 && pixels[i+2] === 148) ramp++;
            }
            return ground > 1000 && ramp > 100;
        }""", timeout=10000)
        command = locator("#command")
        page.keyboard.down("ArrowLeft")
        expect(command).to_have_text("Steer left")
        page.keyboard.down("w")
        expect(command).to_have_text("Forward left")
        page.keyboard.up("ArrowLeft")
        expect(command).to_have_text("Forward")
        page.keyboard.up("w")
        expect(command).to_have_text("Ready", timeout=15000)
        expect(locator("#run")).to_have_text("Run simulation")
        for key, label in [("ArrowUp", "Forward"), ("s", "Reverse"), ("ArrowRight", "Steer right"),
                           ("ArrowDown", "Reverse"), ("q", "Spin left"), ("e", "Spin right")]:
            page.keyboard.down(key)
            expect(command).to_have_text(label)
            if key in ("q", "e"):
                expect(locator("#rate")).to_contain_text("rad/s")
            page.keyboard.up(key)
        page.keyboard.down("a")
        page.evaluate("window.dispatchEvent(new Event('blur'))")
        page.keyboard.up("a")
        expect(command).to_have_text("Ready")
        assert not locator("#keys .active").count()
        page.set_viewport_size({"width": 390, "height": 844})
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        button = locator("#keys [data-key=d]")
        button.scroll_into_view_if_needed()
        box = button.bounding_box()
        page.mouse.move(box["x"] + box["width"]/2, box["y"] + box["height"]/2)
        page.mouse.down()
        expect(command).to_have_text("Steer right")
        page.mouse.up()
        locator("#restart").click()
        expect(locator("#returns")).to_have_text(initial_scan)
        page.screenshot(path=results / (prefix + "mujoco-mobile.png"))
        page.set_viewport_size({"width": 1280, "height": 800})
    locator("#run").click()
    page.wait_for_function("parseFloat(document.querySelector('#clock').textContent) > .15")
    locator("#run").click()
    assert int(locator("#contacts").text_content()) > 0
    wheel_forces()
    locator("#restart").click()
    expect(locator("#clock")).to_have_text("0.00 s")
    locator("[data-course=bridge]").click()
    ready()
    expect(locator("#course-note")).to_contain_text("planks")
    assert camera_image() != initial_camera
    page.screenshot(path=results / (prefix + "bridge.png"))
    locator("#run").click()
    page.wait_for_function("parseFloat(document.querySelector('#clock').textContent) > .5")
    locator("#run").click()
    wheel_forces()
    locator("[data-course=moon]").click()
    ready()
    expect(locator("#course-note")).to_contain_text("Mons Mouton")
    expect(locator("#sun-controls")).to_be_visible()
    expect(locator("#soil")).to_have_value("scm")
    blank_soil = "Sinkage 0 mm · Deepest rut 0 mm"
    expect(locator("#soil-stats")).to_have_text(blank_soil)
    fill, lamps = locator("#fill-light"), locator("#headlights")
    expect(fill).to_be_checked()
    expect(lamps).to_be_checked()
    day = camera_image()
    page.screenshot(path=results / (prefix + "moon.png"))
    # At a 15° down tilt the first two rocks flank the stereo image.
    # At 09:00 the left one is behind a rim while the right one is lit.
    # Check inside both silhouettes, independently of the soil brightness.
    locator("#pitch").fill("15")
    def rock_peaks(hour):
        locator("#hour").fill(hour)
        return locator("#camera-image").evaluate("""async c => {
            await new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r)));
            const ctx = c.getContext('2d'), w = c.width, h = c.height;
            function peak(x, y, width) {
                const data = ctx.getImageData(x*w, y*h, width*w, .038*h).data;
                let max = 0;
                for (let i=0; i<data.length; i+=4) max = Math.max(max, data[i]);
                return max;
            }
            return [peak(.06, .722, .05), peak(.82, .46, .035)];
        }""")

    left, right = rock_peaks("9")
    assert left < 75 and right > 90, (left, right)
    page.screenshot(path=results / (prefix + "moon-shadow.png"))
    assert rock_peaks("14")[0] > 90
    locator("#hour").fill("10.5")
    locator("#pitch").fill("0")
    # Repeat the low mobile view across the crater rim at 10:30. The
    # ordinary perspective screenshot misses artifacts on the far slopes.
    page.set_viewport_size({"width": 394, "height": 756})
    locator("#angle").select_option("front")
    box = locator("#scene").bounding_box()
    x, y = box["x"] + box["width"]/2, box["y"] + box["height"]/2
    page.mouse.move(x, y)
    page.mouse.wheel(0, 1550)
    page.mouse.down()
    page.mouse.move(x, y+6)
    page.mouse.up()
    expect(locator("#angle")).to_have_value("free")
    locator("#viewport").screenshot(path=results / (prefix + "moon-low.png"))
    page.set_viewport_size({"width": 1280, "height": 800})
    locator("#home").click()
    locator("#hour").fill("0")
    expect(locator("#solar-angles")).to_contain_text("Elevation -3.1°")
    assert locator("#camera-image").screenshot() != day
    # Sample the paused stereo feed after each switch, without moving the
    # Sun or restarting the solver. Count lit and distinctly blue pixels.
    locator("#pitch").fill("15")
    def night_pixels():
        return locator("#camera-image").evaluate("""async c => {
            await new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r)));
            const data = c.getContext('2d').getImageData(0,0,c.width,c.height).data;
            let lit = 0, blue = 0;
            for (let i=0; i<data.length; i+=4) {
                if (data[i]+data[i+1]+data[i+2] > 3) lit++;
                if (data[i+2]-data[i] > 30) blue++;
            }
            return [lit,blue];
        }""")

    both, blue = night_pixels()
    assert blue > 500
    fill.uncheck()
    expect(lamps).to_be_checked()
    lit, blue = night_pixels()
    assert 500 < blue <= lit < both
    locator("#viewport").screenshot(path=results / (prefix + "moon-lamps.png"))
    lamps.uncheck()
    assert night_pixels() == [0, 0]
    fill.check()
    expect(lamps).not_to_be_checked()
    lit, blue = night_pixels()
    assert lit > 500 and blue == 0
    lamps.check()
    assert night_pixels()[1] > 500
    locator("#pitch").fill("0")
    locator("#hour").fill("12")
    expect(locator("#solar-angles")).to_contain_text("Elevation 6.1°")
    # Drive with both renderers. Pause to inspect the tracks left behind the
    # rear wheels, then confirm that changing the model clears the history.
    locator("#angle").select_option("tracks")
    locator("#run").click()
    page.wait_for_function("parseFloat(document.getElementById('position').textContent) > 1.0")
    locator("#run").click()
    expect(locator("#run")).to_have_text("Run simulation")
    expect(locator("#soil-stats")).not_to_contain_text("Deepest rut 0 mm")
    rut_readout = locator("#soil-stats").text_content()
    expect(locator("#angle")).to_have_value("tracks")
    locator("#hour").fill("10.5")
    expect(locator("#soil-stats")).to_have_text(rut_readout)
    locator("#viewport").screenshot(path=results / (prefix + "moon-tracks.png"))
    wheel_forces()
    locator("#soil").select_option("rigid")
    expect(locator("#clock")).to_have_text("0.00 s")
    expect(locator("#soil-stats")).to_contain_text("No wheel tracks")
    locator("#soil").select_option("scm")
    expect(locator("#soil-stats")).to_have_text(blank_soil)
    locator("#lidar").check()
    expect(locator("#returns")).to_contain_text("hits")
    if cpu:
        page.keyboard.down("w")
        page.wait_for_function("parseFloat(document.getElementById('position').textContent) > .2")
        page.keyboard.up("w")
        locator("#restart").click()
        expect(locator("#clock")).to_have_text("0.00 s")
        expect(locator("#soil-stats")).to_have_text(blank_soil)
        page.set_viewport_size({"width": 390, "height": 844})
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=results / (prefix + "moon-mobile.png"))
        page.set_viewport_size({"width": 1280, "height": 800})
    locator("[data-course=playground]").click()
    ready()

    def drive_past(x, seconds):
        if cpu:
            locator("#run").click()
            page.wait_for_function("x => parseFloat(document.querySelector('#position').textContent) > x",
                                   arg=x, timeout=90000)
            locator("#run").click()
        else:
            # SwiftShader can take several seconds per terrain frame on CI.
            # Integrate the full run in the loaded app and render its final
            # state. Keep the real-time animation loop covered in Canvas.
            page.evaluate("""async seconds => {
                const {step} = await import(document.querySelector('script[type=module][src]').src);
                const run = document.querySelector('#run');
                run.click();
                step(seconds);
                run.click();
                await new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r)));
            }""", seconds)
            assert abs(float(locator("#clock").text_content().split()[0]) - seconds) < .01
        assert float(locator("#position").text_content().split()[0]) > x
        expect(locator("#run")).to_have_text("Run simulation")

    expect(locator("#sun-controls")).to_be_hidden()
    expect(locator("#soil")).to_have_value("sand")
    expect(locator("#lane")).to_have_value("bands")
    expect(locator("#soil-stats")).to_have_text(blank_soil)
    camera_image()
    locator("#course-note button").click()
    expect(locator("#angle")).to_have_value("map")
    expect(locator("#feed")).to_be_hidden()
    page.screenshot(path=results / (prefix + "playground-map.png"))
    locator("#course-note button").click()
    expect(locator("#feed")).to_be_visible()
    locator("#lane").select_option("moguls")
    locator("#wavelengths button").last.click()
    expect(locator("#profile")).to_contain_text("25 cm")
    expect(locator("#position")).to_have_text("3.711 / 11.500")
    drive_past(5, 4)
    expect(locator("#soil-stats")).not_to_contain_text("Deepest rut 0 mm")
    locator("#angle").select_option("tracks")
    page.screenshot(path=results / (prefix + "playground-tracks.png"))
    wheel_forces()
    locator("#soil").select_option("loose")
    locator("#lane").select_option("bands")
    locator("#wavelengths button").first.click()
    expect(locator("#soil-moved")).to_have_text("Sand moved · 0.0 L")
    locator("#wheel-forces").check()
    drive_past(-10.4, 6)
    expect(locator("#soil-moved")).not_to_have_text("Sand moved · 0.0 L")
    expect(locator("#force-values")).to_contain_text(" N")
    page.screenshot(path=results / (prefix + "loose-sand.png"))
    locator("#angle").select_option("iso")
    locator("#lane").select_option("rocks")
    expect(locator("#force-values")).not_to_contain_text(" N")
    expect(locator("#soil-moved")).to_have_text("Sand moved · 0.0 L")
    expect(locator("#wave-start")).to_be_hidden()
    expect(locator("#profile")).to_contain_text("embedded rock pile")
    drive_past(7.4, 5)
    page.screenshot(path=results / (prefix + "rock-pile.png"))
    locator("#wheel-forces").uncheck()
    locator("#gravity").select_option("9.81")
    locator("#soil").select_option("lunar")
    expect(locator("#soil-moved")).to_be_hidden()
    expect(locator("#gravity")).to_have_value("9.81")
    expect(locator("#clock")).to_have_text("0.00 s")
    expect(locator("#soil-stats")).to_have_text(blank_soil)
    locator("#angle").select_option("iso")
    locator("#lane").select_option("ramp-25")
    expect(locator("#wave-start")).to_be_hidden()
    expect(locator("#profile")).to_contain_text("2.33 m rise")
    locator("#lidar").check()
    expect(locator("#returns")).to_contain_text("hits")
    assert int(locator("#returns").text_content().split()[0].replace(",", "")) > 10000
    if cpu:
        page.set_viewport_size({"width": 390, "height": 844})
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        page.screenshot(path=results / (prefix + "playground-mobile.png"))
        page.set_viewport_size({"width": 1280, "height": 800})
    locator("nav [data-view=clip]").click()
    ready()
    locator("#play").click()
    page.wait_for_function("document.querySelector('#scrub').valueAsNumber > 0")
    locator("#scrub").fill("2.5")
    expect(locator("#elapsed")).to_have_text("2.50 / 8.00 s")
    locator("#rewind").click()
    expect(locator("#scrub")).to_have_value("0")
    locator("nav [data-view=docs]").click()
    expect(locator("article h1")).to_contain_text("PROMISE")
    assert locator("article table").count() > 0
    page.evaluate("""async () => Promise.all([...document.images].map(image => {
        image.loading = 'eager'; return image.decode();
    }))""")
    printing(page, url, cpu, results, prefix)
    assert not errors, errors
    print("Explorer, joint controls, frames, camera, MuJoCo courses, stereo camera, sunlight, "
          "lighting switches, deformable soil, playground, GLB, README and 3D printing passed")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp, sync_playwright() as pw:
        (Path(tmp) / "promise-rover-models").symlink_to(OUT, target_is_directory=True)
        handler = partial(SimpleHTTPRequestHandler, directory=tmp)
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            for cpu in [True, False]:
                args = ["--disable-webgl"] if cpu else ["--enable-unsafe-swiftshader", "--use-angle=swiftshader"]
                print("Testing", "Canvas 2D" if cpu else "WebGL 2", flush=True)
                browser = pw.chromium.launch(executable_path=os.getenv("CHROME") or shutil.which("google-chrome"),
                                             args=args)
                try:
                    smoke(browser.new_page(), f"http://127.0.0.1:{server.server_port}/promise-rover-models/", cpu)
                finally:
                    browser.close()
        finally:
            server.shutdown()
