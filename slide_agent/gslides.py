"""Build Google Slides batchUpdate requests that reuse the user's template (layouts, colors, fonts).

Approach: 4 template slides (cover/bullets/two_column/flow) carry [[TOKEN]] text; each deck slide is
a duplicateObject of one of them followed by replaceAllText. Requests are plain JSON so they can be
sent through the Slides API or an MCP `update_presentation` tool.
"""

import json
from math import ceil

from .schema import Deck

CHAPTER = "g309ef27c3b9_0_39"  # layout ids of the template deck (looked up by displayName)
PROLOGUE = "g309ef27c3b9_0_50"
FONT = "Malgun Gothic"


def rgb(h: str) -> dict:
    h = h.lstrip("#")
    return {k: round(int(h[i : i + 2], 16) / 255, 3) for k, i in (("red", 0), ("green", 2), ("blue", 4))}


NAVY, BODY, CARD, EDGE, ARROW, GRAY = (
    rgb(c) for c in ("132238", "2B3648", "EEF1F5", "E3E8EF", "3E5C76", "6B7685")
)


def _pt(v):
    return {"magnitude": v, "unit": "PT"}


def shape(oid, page, x, y, w, h, kind="TEXT_BOX"):
    return {"createShape": {"objectId": oid, "shapeType": kind, "elementProperties": {
        "pageObjectId": page, "size": {"width": _pt(w), "height": _pt(h)},
        "transform": {"scaleX": 1, "scaleY": 1, "translateX": x, "translateY": y, "unit": "PT"}}}}


def fill(oid, color, edge=None):
    return {"updateShapeProperties": {"objectId": oid, "shapeProperties": {
        "shapeBackgroundFill": {"solidFill": {"color": {"rgbColor": color}}},
        "outline": {"outlineFill": {"solidFill": {"color": {"rgbColor": edge or color}}},
                    "weight": _pt(0.8)}},
        "fields": "shapeBackgroundFill.solidFill.color,outline.outlineFill.solidFill.color,outline.weight"}}


def textbox(oid, page, x, y, w, h, text, size, color=BODY, bold=False, align="START",
            bullets=False, anchor="TOP", spacing=145):
    r = [shape(oid, page, x, y, w, h),
         {"updateShapeProperties": {"objectId": oid, "shapeProperties": {"contentAlignment": anchor},
                                    "fields": "contentAlignment"}},
         {"insertText": {"objectId": oid, "text": text}},
         {"updateTextStyle": {"objectId": oid, "textRange": {"type": "ALL"}, "style": {
             "fontFamily": FONT, "fontSize": _pt(size), "bold": bold,
             "foregroundColor": {"opaqueColor": {"rgbColor": color}}},
             "fields": "fontFamily,fontSize,bold,foregroundColor"}}]
    para = {"alignment": align, "lineSpacing": spacing, "spaceBelow": _pt(4 if bullets else 0)}
    fields = "alignment,lineSpacing,spaceBelow"
    if bullets:
        r.append({"createParagraphBullets": {"objectId": oid, "textRange": {"type": "ALL"},
                                             "bulletPreset": "BULLET_DISC_CIRCLE_SQUARE"}})
        para |= {"indentStart": _pt(18), "indentFirstLine": _pt(4)}
        fields += ",indentStart,indentFirstLine"
    r.append({"updateParagraphStyle": {"objectId": oid, "textRange": {"type": "ALL"},
                                       "style": para, "fields": fields}})
    return r


def card(oid, page, x, y, w, h):
    return [shape(oid, page, x, y, w, h, "ROUND_RECTANGLE"), fill(oid, CARD)]


def _slide(oid, layout, title_id=None):
    req = {"createSlide": {"objectId": oid, "slideLayoutReference": {"layoutId": layout}}}
    out = [req]
    if title_id:
        req["createSlide"]["placeholderIdMappings"] = [
            {"layoutPlaceholder": {"type": "TITLE", "index": 0}, "objectId": title_id},
            {"layoutPlaceholder": {"type": "BODY", "index": 0}, "objectId": oid + "_body"}]
        out.append({"deleteObject": {"objectId": oid + "_body"}})
        out.append({"insertText": {"objectId": title_id, "text": "[[T]]"}})
    return out


def _src(page):
    return textbox(page + "_src", page, 28, 372, 664, 20, "[[SRC]]", 10, GRAY)


# ---- layout geometry (pt; page is 720 x 405)
TOP, H = 84, 270
LX, LW, RX, RW = 28, 322, 370, 322
N_STEPS, BH, BGAP, BTOP = 6, 24, 14, 134


def template_requests(old_slide_ids: list[str]) -> list[dict]:
    r: list[dict] = []
    # cover (Chapter layout)
    p = "tpl_cover"
    r += _slide(p, CHAPTER)
    r += textbox(p + "_t", p, 40, 150, 640, 50, "[[T]]", 34, NAVY, True, "CENTER", anchor="MIDDLE")
    r += textbox(p + "_s", p, 40, 208, 640, 40, "[[S]]", 16, BODY, False, "CENTER", anchor="MIDDLE")
    # wide bullets
    p = "tpl_bullets"
    r += _slide(p, PROLOGUE, p + "_t")
    r += card(p + "_c", p, 28, TOP, 664, H)
    r += textbox(p + "_h", p, 50, TOP + 16, 620, 40, "[[H]]", 16, NAVY, True)
    r += textbox(p + "_b", p, 50, TOP + 62, 620, 190, "[[B]]", 15, BODY, bullets=True)
    r += _src(p)
    # two columns
    p = "tpl_two"
    r += _slide(p, PROLOGUE, p + "_t")
    for k, x, w in (("l", LX, LW), ("r", RX, RW)):
        r += card(f"{p}_c{k}", p, x, TOP, w, H)
        r += textbox(f"{p}_h{k}", p, x + 20, TOP + 16, w - 40, 40, f"[[{k.upper()}H]]", 15, NAVY, True)
        r += textbox(f"{p}_b{k}", p, x + 20, TOP + 62, w - 40, 190, f"[[{k.upper()}B]]", 13, BODY,
                     bullets=True)
    r += _src(p)
    # flow: copy of the two-column slide; the right card holds a vertical flow instead of bullets
    p = "tpl_flow"
    r.append({"duplicateObject": {"objectId": "tpl_two", "objectIds": {
        "tpl_two": p, "tpl_two_br": p + "_brx"}}})
    r.append({"deleteObject": {"objectId": p + "_brx"}})
    for k in range(N_STEPS):
        y = BTOP + k * (BH + BGAP)
        bx = f"{p}_b{k}"
        r += [shape(bx, p, RX + 22, y, RW - 44, BH, "ROUND_RECTANGLE"), fill(bx, {"red": 1, "green": 1, "blue": 1}, EDGE)]
        r += [{"updateShapeProperties": {"objectId": bx, "shapeProperties": {"contentAlignment": "MIDDLE"},
                                         "fields": "contentAlignment"}},
              {"insertText": {"objectId": bx, "text": f"[[S{k + 1}]]"}},
              {"updateTextStyle": {"objectId": bx, "textRange": {"type": "ALL"}, "style": {
                  "fontFamily": FONT, "fontSize": _pt(12), "foregroundColor": {"opaqueColor": {"rgbColor": BODY}}},
                  "fields": "fontFamily,fontSize,foregroundColor"}},
              {"updateParagraphStyle": {"objectId": bx, "textRange": {"type": "ALL"},
                                        "style": {"alignment": "CENTER"}, "fields": "alignment"}}]
        if k < N_STEPS - 1:
            r += textbox(f"{p}_a{k}", p, RX + 22, y + BH - 1, RW - 44, BGAP + 2, "↓", 10, ARROW,
                         align="CENTER", anchor="MIDDLE", spacing=100)
    return r + [{"deleteObject": {"objectId": s}} for s in old_slide_ids]


def _rep(page, token, text):
    return {"replaceAllText": {"containsText": {"text": f"[[{token}]]", "matchCase": True},
                               "replaceText": text, "pageObjectIds": [page]}}


def _join(lines):
    return "\n".join(lines)


def deck_requests(deck: Deck) -> list[list[dict]]:
    """One request list per deck slide (send in order after template_requests)."""
    out = []
    for i, s in enumerate(deck.slides):
        pg = f"slide{i:02d}"
        if s.layout == "title":
            tpl, reps = "tpl_cover", [("T", s.title), ("S", s.subtitle)]
            ids = {tpl: pg}
        elif s.layout == "bullets":
            tpl, ids = "tpl_bullets", {"tpl_bullets": pg}
            reps = [("T", s.title), ("H", s.subtitle), ("B", _join(s.bullets))]
        elif s.layout == "two_column":
            tpl, ids = "tpl_two", {"tpl_two": pg}
            reps = [("T", s.title), ("LH", s.left_title), ("LB", _join(s.bullets)),
                    ("RH", s.right_title), ("RB", _join(s.right_bullets))]
        else:
            tpl = "tpl_flow"
            n = min(len(s.flow), N_STEPS)
            ids = {tpl: pg} | {f"tpl_flow_b{k}": f"{pg}_b{k}" for k in range(N_STEPS)} \
                | {f"tpl_flow_a{k}": f"{pg}_a{k}" for k in range(N_STEPS - 1)}
            reps = [("T", s.title), ("LH", s.subtitle), ("LB", _join(s.bullets)), ("RH", s.flow_title)]
            reps += [(f"S{k + 1}", s.flow[k]) for k in range(n)]
        reps.append(("SRC", "근거: " + ", ".join(s.sources[:3]) if s.sources else ""))
        reqs: list[dict] = [{"duplicateObject": {"objectId": tpl, "objectIds": ids}},
                            {"updateSlidesPosition": {"slideObjectIds": [pg], "insertionIndex": 4 + i}}]
        reqs += [_rep(pg, t, v) for t, v in reps]
        if s.layout == "flow":  # drop unused steps, highlight the last one
            for k in range(n, N_STEPS):
                reqs.append({"deleteObject": {"objectId": f"{pg}_b{k}"}})
            for k in range(max(n - 1, 0), N_STEPS - 1):
                reqs.append({"deleteObject": {"objectId": f"{pg}_a{k}"}})
            last = f"{pg}_b{n - 1}"
            reqs += [fill(last, NAVY),
                     {"updateTextStyle": {"objectId": last, "textRange": {"type": "ALL"}, "style": {
                         "bold": True, "foregroundColor": {"opaqueColor": {"rgbColor": {"red": 1, "green": 1, "blue": 1}}}},
                         "fields": "bold,foregroundColor"}}]
        out.append(reqs)
    return out


def notes_requests(deck: Deck, note_ids: list[str]) -> list[dict]:
    return [{"insertText": {"objectId": nid, "text": s.notes}}
            for s, nid in zip(deck.slides, note_ids) if s.notes]


def lint(deck: Deck) -> list[str]:
    """Rough overflow check (Korean ~1em/char, ASCII ~0.55em)."""
    def lines(text, size, width):
        em = sum(1.0 if ord(c) >= 0x1100 else 0.55 for c in text)
        return ceil(em * size / width)
    w = []
    for i, s in enumerate(deck.slides, 1):
        if len(s.title) > 26:
            w.append(f"slide {i}: title {len(s.title)} chars (>26)")
        card_w = 620 if s.layout == "bullets" else LW - 40 - 18
        size = 15 if s.layout == "bullets" else 13
        for name, bl in (("bullets", s.bullets), ("right", s.right_bullets)):
            n = sum(lines(b, size, card_w) for b in bl)
            if n * size * 1.45 + 4 * len(bl) > 190:
                w.append(f"slide {i}: {name} too long ({n} lines)")
        if any(len(x) > 21 for x in s.flow):
            w.append(f"slide {i}: flow label > 21 chars")
        if len(s.flow) > N_STEPS:
            w.append(f"slide {i}: >{N_STEPS} flow steps")
    return w


if __name__ == "__main__":
    import sys
    from pathlib import Path
    deck = Deck.model_validate_json(Path(sys.argv[1]).read_text())
    print("\n".join(lint(deck)) or "lint ok")
    Path(sys.argv[2]).mkdir(exist_ok=True)
    olds = json.loads(sys.argv[3])
    Path(sys.argv[2], "00_template.json").write_text(json.dumps(template_requests(olds), ensure_ascii=False, separators=(",", ":")))
    for i, rq in enumerate(deck_requests(deck)):
        Path(sys.argv[2], f"{i + 1:02d}_slide.json").write_text(json.dumps(rq, ensure_ascii=False, separators=(",", ":")))
