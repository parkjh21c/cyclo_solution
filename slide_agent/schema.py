"""Deck spec: the contract between the LLM stages and the renderers."""

from typing import Literal

from pydantic import BaseModel, Field


class Slide(BaseModel):
    layout: Literal["title", "bullets", "flow", "two_column"]
    title: str = Field(description="Short topic, at most 24 characters.")
    subtitle: str = Field("", description="One-sentence takeaway (<= 45 chars). Card heading / cover subtitle.")
    left_title: str = ""
    right_title: str = ""
    flow_title: str = "동작 흐름"
    bullets: list[str] = Field(default_factory=list, description="At most 4 lines, each <= 36 characters.")
    flow: list[str] = Field(
        default_factory=list, description="Ordered steps for a flow diagram (3-6), each <= 18 characters."
    )
    right_bullets: list[str] = Field(default_factory=list, description="two_column right side.")
    notes: str = Field("", description="Speaker notes: the detailed explanation.")
    sources: list[str] = Field(
        default_factory=list, description="Evidence, e.g. 'src/foo.py:42'. Required for body slides."
    )


class Deck(BaseModel):
    title: str
    audience: str
    slides: list[Slide]
