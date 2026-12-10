---
name: yams-docs-review
description: Review or write the YAMS docs (the GitBook pages under docs/) so a new FRC programmer can learn YAMS from them. Use when adding, editing or reviewing any page under docs/, when restructuring a SUMMARY.md, or when someone says the docs are hard to learn from. Checks the learning path, page type, length, examples and YAMS house style, applies Google's developer documentation style guide, and reports where a beginner gets stuck.
---

# YAMS docs review

The docs live in this repository under `docs/`, one folder per GitBook space: `docs/home`, `docs/documentation` (tutorials, how-to guides, concepts), `docs/api-reference` and `docs/changelog`. `docs/gitbook-docs.yaml` lists the spaces.

The docs exist so that a student who has never used YAMS can get a mechanism moving, tune it, and run it on a robot. Accuracy matters, but a page that is accurate and still leaves the reader stuck has failed. Review every page as that student.

## The reader

Assume the reader:

* Knows basic Java (classes, fields, methods) or basic C++.
* Has used WPILib a little, but may not know command-based programming well.
* Does not know PID, feedforward or motion profiles beyond the names.
* Has never used YAMS, YAMG or the YAMS Live Tuner.
* Is often reading on a phone at a build meeting, with a robot that does not move yet.
* Is a high school student with a short attention span. They skim, and give up at the first wall of text.

If a page needs more than this, it says so at the top and links to where to learn it (WPILib docs for command-based and PID basics).

## Step 1: Place the page in the learning path

Read `docs/documentation/SUMMARY.md` first (or the `SUMMARY.md` of the space the page is in). Decide which type the page is, and check that it sits in the matching section:

| Type | Answers | Belongs in | Must not contain |
| --- | --- | --- | --- |
| Tutorial | "Teach me, start to finish" | Tutorials | Options the reader does not need yet, tables of every method |
| How-to | "How do I do X on my robot?" | How-to | Background theory beyond a sentence or two, with a link for more |
| Concept | "Why does it work this way?" | Understanding | Step-by-step instructions, full option lists |
| Reference | "What does this option do?" | Reference (`docs/api-reference`, one page per config class) | Tutorials, opinions, long stories |

Flag any page that mixes two types. A multi-step walkthrough (such as the AdvantageKit steps) is a tutorial, wherever it currently sits.

## Step 2: Walk the page as the reader

Go through the page top to bottom and ask at each section:

1. **Do I know every word here yet?** Flag terms used before they are explained or linked: `SmartMotorController`, mechanism, setpoint, closed loop, `kG`, stator current, soft limit, verbosity, op mode, `Notifier`.
2. **Can I tell what I should see now?** Every tutorial step ends with something the reader can check: it builds, a value shows on the dashboard, the mechanism moves. A step that only adds code with nothing to check is a stuck point.
3. **What do I do if it did not work?** Each tutorial step names the one or two most likely failures and how to fix them (wrong CAN ID, inverted motor, mechanism not in `simulationInit`, wrong op mode, forgot the vendor library).
4. **Where do I go next?** GitBook already shows Previous and Next buttons at the end of every page, in table of contents order, so tutorial pages must not add a "Next" section that links the following step. Flag one if you find it. Only the last page of a tutorial, or a page whose next step is somewhere other than the following page in the table of contents, should point the reader on, under a heading that says what it is, such as "Read more" or the step's name.

## Step 3: Check the whole path, not just the page

When reviewing a tutorial or the table of contents, check the reader can get through this whole sequence without leaving the tutorials:

1. Pick a flavor and create the project.
2. Understand the three layers in a sentence each: the motor controller (`SmartMotorController` and its config), the mechanism (`Arm`, `Elevator`, `Pivot`, `FlyWheel`), and the subsystem or `Mechanism` that turns it into commands.
3. See something move in simulation, as early as possible.
4. Tune it: find `kG` or `kS`, then `kP`, then the profile, with the numbers to try and what the graph should look like.
5. Run it on the real robot safely: CAN IDs, direction check at low voltage, starting position, soft limits, first enable.
6. Fix it when it misbehaves: a troubleshooting page for the common failures.

Any missing step is the most important finding in the review.

## Step 4: Size and repetition

* A tutorial step should be readable in one sitting: aim for under about 1,200 words in one tab.
* A concept page explains one idea. Over about 2,500 words, it is probably several pages.
* A reference page can be long, but every option gets a heading, a one line summary first, then the detail.
* When two tutorials repeat the same steps (arm and elevator), the second should say what is the same, link back, and spend its words on what differs (gravity, linear units, carriage mass).
* Flag two pages that explain the same confusion in different ways (for example `run()` vs `runTo()` and setpoint methods). Merge them, or give each a clear different job.

### Easy to scan

Every page, reference pages included, should be quick to read on a phone:

* **Short sentences.** Aim for under about 25 words. Split any sentence over about 35 words.
* **Short paragraphs.** Split a paragraph over about 70 words, or turn it into bullets or numbered steps. One idea per bullet.
* **Lists, not long sentences.** Three or more items, options or cases in one sentence become a bulleted list.
* **Plain words.** Write "use", not "utilize", "start from", not "seed", and "isn't", not "is not". Explain a term the first time it appears.
* **Tables only for short cells,** such as numbers, names, units and ✅ / ⚠️ comparison grids. A table with a sentence in any cell scrolls sideways on a phone: make it a list, with the first column in bold (`**name**: what it does`). When a table becomes a list, update text that points at it ("the table below", "each row", "the Download column").
* **Keep every fact and link** when shortening. Split and reword, don't cut content.

A wall of text or a wide prose table on a tutorial or how-to page is **Major**: the reader stops there.

### Splitting a long page into subpages

When a concept page runs long or mixes types (a concept with a setup walkthrough, troubleshooting or a complete example), split it the way Swerve Drive, Arms, Elevators, Turrets/Wrists, Flywheels/Intakes, Exponential profiles and EasyCRT are split:

* **Turn the page into a folder.** Move `page.md` to `page/README.md` with `git mv`. GitBook serves a folder's README at the old URL, so links and bookmarks keep working. Relative links and image paths in the moved text gain one `../`.
* **The overview keeps the concept:** how it works, creating and controlling it, its options. It ends with a "More on ..." table listing each subpage and what it covers.
* **Each subpage covers one job,** such as "Configure and tune an arm", "Gear layouts" or "Troubleshooting EasyCRT", and opens with a sentence saying what it covers and linking back to the overview.
* **Nothing says "above" or "below" about text on another page.** Link to it by name instead.
* **Update every link into a moved section,** across the documentation and API reference spaces, and in other repos' docs that link here (YAGSL's `docs/`). Keep a short section with the old heading where other pages link to it, pointing to the new place, so the old anchor still lands somewhere.
* **Renaming a page changes its URL.** `.gitbook.yaml` redirects are ignored by this repo's site setup, so add the redirect in GitBook's site settings, and say so in the PR.
* **Parallel variants go in tabs, not headings:** one tab per mechanism (Elevator, Arm, Flywheel, Custom) rather than four "For elevators" headings. Check nothing links to the headings first.

### Steps: steppers first, sub-step pages for complex work

Anything the reader does in order, such as setup steps, a tuning sequence or checks on the robot, goes in a GitBook stepper on the page, not in numbered headings:

```markdown
{% stepper %}
{% step %}
### Turn the wheels

What to do, then **Check it:** what the reader should see.
{% endstep %}

{% step %}
### Tune the azimuth kP

...
{% endstep %}
{% endstepper %}
```

* **Prefer one page with a stepper.** If the steps fit in one sitting (the sizes above), keep them on one page. A how-to with three to eight steps belongs on one page.
* **Split into sub-step pages only for complex work:** when a single step needs its own code tabs and a complete file, or the steps together are far too long for one page. The tutorials do this: Arm has a page per step, under the Arm overview page in `SUMMARY.md`. Each sub-step page still puts its own parts in a stepper.
* **Step headings have no numbers.** The stepper numbers the steps, so `### Turn the wheels`, not `### 1. Turn the wheels`. Inside a step, a further heading goes one level down (`####`).
* **Each step ends with something to check,** as Step 2 asks.
* **Tabs can go inside a step, but tabs cannot go inside tabs.** For a stepper inside a tab (one per mechanism, or per tool), flatten any code-language tabs in its steps into a short list or separate code blocks.
* **Keep what is not a step outside the stepper:** "Before you start", "The complete file", "Check it", "What you should see" and "If it did not work".
* **Point at a step by its name, not its number,** such as "as in [Tune the azimuth kP](#tune-the-azimuth-kp)": the numbers move when a step is added.

Flag numbered headings (`## 1. ...`) for ordered steps as **Minor**. Flag a short sequence spread across several pages, or a long one crammed into a single stepper, as **Major**.

## Step 5: Examples

* Every code block compiles as shown, or says clearly that it is a fragment and where it goes.
* Every tutorial has a complete file at the end, with imports.
* Java, Commands v3 and C++ tabs agree with the Commands v2 tab, apart from the documented differences.
* Placeholder gains are called out as placeholders, with what the reader should expect to see with them.
* A complete file has its imports. Check every call in it exists in the current API (the Javadoc's search index lists every method).
* CAN devices in examples are on `CANPort.CAN_S0` (from `org.wpilib.hardware.bus.CANPort`), the SystemCore's first CAN port, not `CANPorts.fromBusId(1)`. Anything on FIRST A301 motors is on `CANPort.CAN_D0`, the MotionCore's first CAN port.
* Every code fence closes on a line of its own. Text after a closing ` ``` ` leaves the block open, and the rest of the page renders as code. Each page has an even number of fence lines.

## Step 6: YAMS house style

These apply to every page:

* No em dashes. Use a comma, colon, parentheses or a new sentence.
* Example robot code uses the `first.robot` package with `first/Main.java`, never `frc.robot`.
* Say SystemCore, never RIO or roboRIO.
* Describe how the current code works, plainly. Never write "needs a release newer than X" or "in releases greater than X". Mention a gap until the next release in the PR, not on the page.
* Past changelog entries are a record of each release: fix their formatting, but don't rewrite them.
* Intakes, rollers, feeders and indexers use the `FlyWheel` mechanism, even open loop.
* At most one YAMS mechanism per subsystem, so live tuning works.
* Swerve examples use `drive.getField2d()`, never a new `Field2d`.
* Commands v3 code uses `while (true)` with `yield` coroutines, never `runRepeatedly` or Commands v2 decorator chains.
* Java signatures take WPILib `Measure` types, never `double` for physical quantities. `Telemetry.log` takes a `Measure` directly.
* Images have alt text that describes what the reader should notice.
* Link text names the destination ("Live tuning"), never "here".
* Never tell the reader to press Enter on a dashboard: that disables the robot. Values are applied by clicking away from the field.
* **Link every function and class.** In `docs/documentation`, every YAMS function or class named in inline code links to the section of its page in the API reference that lists it, such as ``[`setAngle(...)`](../../../api-reference/java-reference/mechanisms/arm.md#command-factories)``. In `docs/api-reference`, every YAMS class and function links to the hosted Javadoc, at the method's anchor. Leave user code (`Robot.robotPeriodic()`), WPILib methods and C++ names as plain code. A class not in the hosted Javadoc yet (such as one still in an open PR) stays plain until it is released.
* **Link the right class.** A method name several classes share (`withTelemetry`, `withGyro`, `run`, `clone`) links to the class the sentence is about. A command the reader writes themselves, such as a tutorial's `driveFieldRelative`, is not linked.
* **A class with no API reference page gets one** before it is linked, in the format of its neighbours (constructors, methods tables, an example, related pages), and is added to the API reference `SUMMARY.md`.
* **Never put a link inside a link.** Code such as `setSwerveModuleStates(SwerveModuleVelocity[])` holds square brackets; check it is wrapped once.
* **Anchors follow GitBook's ids:** lowercase, `&` becomes `and`, `<` and `>` become `less-than` and `greater-than`, apostrophes are dropped, and every other run of punctuation and spaces becomes one hyphen. "Builder methods: gearing & measurement" is `#builder-methods-gearing-and-measurement`. A link or code in a heading does not change its id.
* **Links to another GitBook space are relative paths** to the Markdown file, with the anchor, like links within a space: from `docs/documentation/understanding/arms/README.md`, `../../../api-reference/java-reference/mechanisms/arm.md#command-factories`. GitBook resolves them to the right page (`/api-reference/java-reference/mechanisms/arm#command-factories`), and the link checks can see a broken one, which they cannot with an absolute `https://yams.yassrobotics.com/...` URL. Links to the examples use their GitHub URL on master.
* Headings are not escaped: `\## Heading` renders as text.

## Step 7: Check it renders

GitBook adds a preview to each PR: `gh pr checks <number>` lists a "GitBook (./documentation)" and a "GitBook (./api-reference)" check whose link is the preview revision. Open every page the PR changes in the preview, not on the live site, and look for Markdown that rendered as text: `{% %}` tags, `](https://` link syntax, code fences, table rows, `**`, `#` headings and raw HTML. Check every relative link, image and anchor resolves, and that every link added to the API reference or the Javadoc lands on an anchor that exists. Then view each page at phone width: no table or text should scroll the page sideways.

Flag anything that renders wrong as a **Blocker**.

## Step 8: Apply Google's developer documentation style

After the YAMS steps, review the page against Google's developer documentation style guide, in [google/technical-documentation.md](google/technical-documentation.md). Before an audit or a rewrite, read [google/references/audit-checklist.md](google/references/audit-checklist.md): cite its rule IDs (R1, S2, P7...), and only the ones you have read. Read the other files in [google/references](google/references/) when a finding needs one.

Work in its severity order: wrong facts first, then structure (page type, headings, tables, steps), then voice, then words. Check every function, option and behavior against the code before judging the prose.

The YAMS rules on this page win where the two differ. Already settled:

* **No serial comma.** "kP, kI and kD". Rule W8's serial comma does not apply.
* **How-to titles are questions**, "How do I set up EasyCRT?", to match the how-to sections. Every other heading follows S2: an imperative for a task ("Create an arm"), a noun phrase for a concept ("Where the closed loop runs"), and no "-ing" first word. A noun such as "Starting values" or "Tracking differentiators" is fine.
* **Lists instead of tables** whenever a cell holds a sentence (Step 4). A table that stays has short cells, a header row and an introducing sentence (S6). Grids of ✅ and ⚠️ stay tables, with long notes moved below them.
* **Steppers for steps** (Step 4). A stepper satisfies P1. Each step still ends with something to check.
* **"Read more", not "What's next".** Only where the next step isn't the next page in the table of contents (Step 2). Rule R5's verification line still applies inside the page.
* **Pages follow the learning path's types** (Step 1). A step-by-step page belongs in a how-to section, not Understanding, and a long "why" section belongs on a concept page, not a reference page (R2). When a page moves, add a redirect from its old URL to `documentation/.gitbook.yaml`, and update the links and the link text that point to it.
* **Code samples are introduced by a sentence ending in a colon** (P7). A sample with a `{% code title="..." %}` uses its file: "In `RobotContainer.java`, in the constructor:". Example code uses real values, not placeholders, so P8 rarely applies.
* **Say what a value is for, not its type.** On documentation pages, a function or value gets a sentence on when to use it. Signatures, return types and the C++ equivalents belong in the API reference (W6, R6).
* **The reader is a high school student** (The reader). Rule W6 is strict: define or link every term on first use.

## Report

Report findings as a table, worst first:

| Severity | Page | Where | Rule | Stuck point | Fix |
| --- | --- | --- | --- | --- | --- |

Rule is a YAMS step ("Step 4") or a Google rule ID with its name ("S2 Task headings"). For a page-by-page review, also give each page its score from the Quick Diagnostic in [google/technical-documentation.md](google/technical-documentation.md), and the rows it fails.

Severity:

* **Blocker:** the reader cannot continue (a missing step in the path, code that does not compile, a step with no way to check it worked).
* **Major:** the reader continues but is confused or learns the wrong thing (an unexplained term, a page in the wrong section, a mixed-type page).
* **Minor:** style, length or house-style issues.

End with the single change that would help the most readers, if only one gets made.

When asked to fix rather than review, make the Blocker and Major fixes, keep the page's existing tabs and structure, and follow the house style above.
