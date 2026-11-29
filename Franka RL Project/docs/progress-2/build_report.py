"""Build the Progress 2 PDF and plots from the MATLAB validation evidence."""
import csv
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import Image, PageBreak, Paragraph, SimpleDocTemplate, Table, TableStyle


ROOT = Path(__file__).resolve().parent
EVIDENCE = ROOT / "evidence"
BASELINE = ROOT.parents[1] / "progress 2"
TEAL = "#176A70"
INK = "#162B3A"
PALE = "#EDF4F5"
RED = "#AC4439"
STYLES = {
    "kicker": ParagraphStyle("kicker", fontName="Helvetica-Bold", fontSize=9,
                             textColor=TEAL, spaceAfter=9),
    "title": ParagraphStyle("title", fontName="Helvetica-Bold", fontSize=25,
                            leading=29, textColor=INK, spaceAfter=13),
    "section": ParagraphStyle("section", fontName="Helvetica-Bold", fontSize=13,
                              leading=16, textColor=TEAL, spaceBefore=13, spaceAfter=6),
    "body": ParagraphStyle("body", fontSize=10.5, leading=15, textColor=INK, spaceAfter=8),
    "cell": ParagraphStyle("cell", fontSize=9.5, leading=13, textColor=INK),
    "header": ParagraphStyle("header", fontName="Helvetica-Bold", fontSize=9.5,
                             leading=13, textColor=colors.white),
}


def read_csv(name, folder=EVIDENCE):
    with (folder / name).open(newline="", encoding="utf-8-sig") as input_file:
        return list(csv.DictReader(input_file))


def flag(value):
    return value.lower() in ("true", "1")


def para(value, style="body"):
    return Paragraph(str(value), STYLES[style])


def table(rows, widths):
    entries = [[para(value, "header" if i == 0 else "cell") for value in row]
               for i, row in enumerate(rows)]
    result = Table(entries, colWidths=widths, hAlign="LEFT")
    result.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor(TEAL)),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.HexColor(PALE), colors.white]),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("TOPPADDING", (0, 0), (-1, -1), 6),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
    ]))
    return result


def trace_plot(rows, filename):
    steps = [int(row["Step"]) for row in rows]
    rewards = [float(row["Reward"]) for row in rows]
    done = [int(flag(row["Done"])) for row in rows]
    fig, (upper, lower) = plt.subplots(2, 1, sharex=True, figsize=(7.6, 2.35),
                                      height_ratios=[2, 1], layout="constrained")
    upper.plot(steps, rewards, color=TEAL, linewidth=1.4)
    upper.scatter(steps[-1], rewards[-1], color=RED, s=20, zorder=3)
    if max(abs(value) for value in rewards) < 1e-10:
        upper.set_ylim(-0.1, 0.1)
        upper.set_yticks([-0.1, 0, 0.1])
    upper.set_ylabel("Reward")
    lower.step(steps, done, where="post", color=TEAL)
    lower.scatter(steps[-1], done[-1], color=RED, s=20, zorder=3)
    lower.set(ylim=(-0.15, 1.25), yticks=[0, 1], ylabel="Done", xlabel="Action step")
    for ax in (upper, lower):
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=0.25)
    fig.savefig(EVIDENCE / filename, dpi=180)
    plt.close(fig)


def footer(canvas, document):
    canvas.setStrokeColor(colors.HexColor(PALE))
    canvas.line(54, 44, A4[0] - 54, 44)
    canvas.setFont("Helvetica", 8)
    canvas.setFillColor(colors.HexColor(TEAL))
    canvas.drawString(54, 30, "MCT464  /  FALL 2026  /  PROGRESS 2")
    canvas.drawRightString(A4[0] - 54, 30, str(document.page))


def main():
    resets = read_csv("reset_checks.csv")
    checks = read_csv("constraint_checks.csv")
    hold = read_csv("sequence_hold.csv")
    collision = read_csv("sequence_collision.csv")
    baseline = read_csv("random_policy_cases.csv", BASELINE)
    summary, = read_csv("random_policy_summary.csv", BASELINE)
    trace_plot(hold, "sequence_hold.png")
    trace_plot(collision, "sequence_collision.png")
    counts = Counter(row["Status"] for row in baseline)
    final_errors = [100 * float(row["FinalWindowMaxErrorM"]) for row in baseline
                    if row["Status"] == "completed"]
    distances = [100 * float(row["InitialErrorM"]) for row in resets]
    speeds = [1000 * float(row["SpeedMps"]) for row in resets]
    valid = sum(all(flag(row[key]) for key in
                    ("JointLimitsOK", "CollisionFree", "PathInWorkspace")) for row in resets)
    max_hold = max(100 * float(row["TrackingErrorM"]) for row in hold)
    team = (
        "Yousef Mohamed gharib (23P0159) &nbsp; | &nbsp; Basmala Helmy Lotfy Mohamed (23P0359)<br/>"
        "Yousef Ahmed Elbaz (23P0032) &nbsp; | &nbsp; Mostafa Elmoriah (23p0036)<br/>"
        "Aya allah muhamed (2200627) &nbsp; | &nbsp; Menna Hatem (23P0022)"
    )
    story = [
        para("AIN SHAMS UNIVERSITY  /  FACULTY OF ENGINEERING", "kicker"),
        para("MCT464  /  SELECTED TOPICS IN ROBOTICS &amp; AI", "kicker"),
        para("Franka Panda Moving-Target Tracking", "title"),
        para("<b>Progress 2</b> &nbsp; | &nbsp; Environment implementation and validation"),
        para(team),
        para("1. Environment and reset validation", "section"),
        para("The MATLAB <font face='Courier'>rlFunctionEnv</font> adapter exposes reset and step "
             "callbacks. Reset samples a collision-free start and a straight target path, then "
             "returns the 24-element observation. The callbacks pass task state through "
             "<font face='Courier'>LoggedSignals</font>. Step clips the seven joint increments, "
             "checks the proposed pose, advances the target, and returns the observation, reward "
             "and termination flag."),
        para(f"All <b>{valid} of {len(resets)} resets</b> passed the joint-limit, self-collision, and "
             f"workspace checks (seed {summary['ResetSeed']}). Initial tracking errors ranged from "
             f"{min(distances):.2f} to {max(distances):.2f} cm. Target speeds ranged from "
             f"{min(speeds):.2f} to {max(speeds):.2f} mm/s. Each target path was checked at both "
             "endpoints. A straight line between two points inside the workspace box stays inside it."),
        para("Constraint checks", "section"),
        table([
            ["Check", "Requested (rad)", "Applied (rad)", "Done", "Reward / outcome"],
            *[[row["Check"].replace("-", " ").capitalize(), f"{float(row['RequestedRad']):.4f}",
               f"{float(row['AppliedRad']):.4f}", str(int(flag(row["Done"]))),
               row["Status"] if row["Check"] == "action-clipping" else
               f"{float(row['Reward']):.0f} / {row['Status']}"] for row in checks],
        ], [101, 91, 82, 46, 167]),
        para("MATLAB saved the individual reset and constraint results in "
             "<b>reset_checks.csv</b> and <b>constraint_checks.csv</b>."),
        PageBreak(),
        para("2. Hand-built action sequences", "title"),
        para(f"<b>A. Hold position.</b> Seven zero increments per step with a stationary target "
             f"within tolerance. The maximum error was {max_hold:.2f} cm. The reward stays near "
             f"zero because the constant-error progress term cancels the tracking cost. "
             f"The termination flag stays at 0 until step {hold[-1]['Step']}, when the episode succeeds."),
        Image(str(EVIDENCE / "sequence_hold.png"), width=487, height=150),
        para(f"<b>B. Move toward a self-colliding home pose.</b> A fixed seven-joint increment "
             f"moves the arm from the ready pose toward home. Step {collision[-1]['Step']} "
             "proposes a collision. The environment rejects the command, returns -250 and sets "
             "the termination flag to 1."),
        Image(str(EVIDENCE / "sequence_collision.png"), width=487, height=150),
        para("The dots mark each terminal step. The raw traces include tracking error, applied "
             "increment magnitude, success and termination reason."),
        PageBreak(),
        para("3. Random-policy baseline", "title"),
        para("The baseline sampled each joint increment independently and uniformly from "
             "[-0.01, 0.01] rad every step. It used 30 moving-target cases with the full "
             "0.01 m/s speed cap, the same environment rules, and a 400-step episode limit. "
             f"Case sampling used seed {summary['CaseSeed']} and random actions used seed "
             f"{summary['ActionSeed']}. The final comparison has its own reserved cases."),
        table([
            ["Metric", "Measured result"],
            ["Successes", f"{summary['Successes']} / {summary['Cases']} ({float(summary['SuccessRate']):.1%})"],
            ["Mean episode return", f"{float(summary['MeanReturn']):.2f}"],
            ["Sample standard deviation", f"{float(summary['StdReturn']):.2f}"],
            ["Minimum and maximum return", f"{float(summary['MinReturn']):.2f} to {float(summary['MaxReturn']):.2f}"],
            ["Termination outcomes", ", ".join(f"{status.replace('-', ' ')} ({count})"
                                                for status, count in sorted(counts.items()))],
        ], [200, 287]),
        para("Episode return is the undiscounted sum of the rewards in one episode. An episode "
             "counts as successful if it completes 400 steps and stays within 2 cm of the target "
             "on every sample in the final 100 steps."),
        para(f"Among the {len(final_errors)} completed episodes, the maximum final-window "
             f"tracking error ranged from {min(final_errors):.2f} to {max(final_errors):.2f} cm."),
        para("Returns by case", "section"),
        table([
            ["Case", "Return", "Case", "Return", "Case", "Return"],
            *[[value for row in (baseline[i], baseline[i + 10], baseline[i + 20])
               for value in (row["Case"], f"{float(row['EpisodeReturn']):.2f}")]
              for i in range(10)],
        ], [52, 110, 52, 110, 52, 111]),
        para("The per-case CSV also records target speed, step count, termination reason and "
             "maximum final-window tracking error when available."),
    ]
    report = SimpleDocTemplate(str(ROOT / "Progress_2_Franka_Panda.pdf"), pagesize=A4,
                               leftMargin=48, rightMargin=48, topMargin=43, bottomMargin=60,
                               title="Progress 2 | Franka Panda Moving-Target Tracking")
    report.build(story, onFirstPage=footer, onLaterPages=footer)


if __name__ == "__main__":
    main()
