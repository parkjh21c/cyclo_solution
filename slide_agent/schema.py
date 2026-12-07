"""Deck spec: the contract between the LLM stages and the renderers."""

from typing import Literal

from pydantic import BaseModel, Field


class Slide(BaseModel):
    layout: Literal["title", "bullets", "flow", "two_column"]
    title: str
    subtitle: str = ""
    bullets: list[str] = Field(default_factory=list, description="At most 5 short lines.")
    flow: list[str] = Field(
        default_factory=list, description="Ordered steps/boxes for a flow diagram (3-6)."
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
