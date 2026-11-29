"""How each planned segment of a successful OMPL solve ended, read from its response message (#362).

`OMPLMotionPlanner.solve` reports one entry per planned segment, `<TOKEN> deadline_reached=<b>`:
the `OMPLTerminationReason` the returned solution satisfies (strongest first: OBJECTIVE_SATISFIED,
COST_THRESHOLD, COST_CONVERGED, MAX_SOLUTIONS; TIME_LIMIT when none holds), and, as a separate
fact, whether that segment's `planning_time` budget had run out when its solve ended.
"""

import re
from dataclasses import dataclass
from typing import Self

from tesseract_robotics.motion_planners_ompl import (
    OMPLTerminationReason,
    terminationReasonFromString,
)

# OMPLMotionPlanner's success form: one entry per planned segment, `_ENTRY_SEPARATOR` between.
_SUCCESS_WITH_REASONS = re.compile(r"^Found valid solution \(termination: (.+)\)$")
_ENTRY_SEPARATOR = ", "
# Inside an entry: the reason token, this separator, then the deadline field.
_FIELD_SEPARATOR = " "
_DEADLINE_FIELD_NAME = "deadline_reached="
_DEADLINE_FIELD = re.compile(rf"^{_DEADLINE_FIELD_NAME}(true|false)$")
_DEADLINE_TRUE = "true"
# Both failure forms start with this: "Failed to find valid solution: " and "Failed invalid input: ".
_FAILURE_PREFIX = "Failed"
# The success form when no segment was planned.
_SUCCESS_WITHOUT_REASONS = "Found valid solution"


class TerminationReasonMissingError(LookupError):
    """The message holds no success-form entry; the error's text says which form it saw."""


class TerminationEntryMalformedError(ValueError):
    """A segment entry is not one or two non-empty space-separated fields."""


class TerminationReasonUnknownError(LookupError):
    """An entry's token names no `OMPLTerminationReason`."""


class DeadlineReachedFieldError(ValueError):
    """An entry's `deadline_reached` field is missing, or is not `deadline_reached=true|false`."""


class TimeLimitWithoutDeadlineError(ValueError):
    """A TIME_LIMIT entry carries `deadline_reached=false`, which the planner never writes."""


@dataclass(frozen=True)
class SegmentTermination:
    """How the solve of one planned segment ended.

    Attributes:
        reason: The strongest criterion the returned exact solution satisfies; TIME_LIMIT when
            none of the criteria set holds.
        deadline_reached: Whether the segment's `planning_time` budget had run out when its
            solve ended: its last solve returned at or after the deadline, or pricing that
            solve's path used up the rest. False means the solve ended with budget left. A met
            criterion can carry either: a threshold met at the deadline is COST_THRESHOLD with
            `deadline_reached` true. TIME_LIMIT always carries `deadline_reached` true; `build`
            refuses an entry that does not.
    """

    reason: OMPLTerminationReason
    deadline_reached: bool

    @classmethod
    def build(cls, entry: str) -> Self:
        """Parse one segment entry of a success-form message.

        Args:
            entry: `<TOKEN> deadline_reached=<true|false>`, as `OMPLMotionPlanner.solve` writes
                it between the message's `, ` separators.

        Returns:
            The entry's reason and deadline fact.

        Raises:
            TerminationEntryMalformedError: The entry is empty, or is not one or two non-empty
                space-separated fields.
            DeadlineReachedFieldError: The entry is a lone token, or its second field is not
                `deadline_reached=true` or `deadline_reached=false`.
            TerminationReasonUnknownError: The token names no `OMPLTerminationReason`.
            TimeLimitWithoutDeadlineError: The entry is TIME_LIMIT with
                `deadline_reached=false`, which the planner never writes.
        """
        fields = entry.split(_FIELD_SEPARATOR)
        if not all(fields) or len(fields) > 2:
            raise TerminationEntryMalformedError(
                f"entry {entry!r} is not '<TOKEN> {_DEADLINE_FIELD_NAME}<true|false>'"
            )
        if len(fields) == 1:
            raise DeadlineReachedFieldError(f"entry {entry!r} has no {_DEADLINE_FIELD_NAME} field")
        token, deadline_field = fields
        try:
            reason = terminationReasonFromString(token)
        except ValueError as error:
            raise TerminationReasonUnknownError(f"{error}, in entry {entry!r}") from error
        deadline = _DEADLINE_FIELD.match(deadline_field)
        if deadline is None:
            raise DeadlineReachedFieldError(
                f"entry {entry!r}: {deadline_field!r} is not "
                f"{_DEADLINE_FIELD_NAME}true or {_DEADLINE_FIELD_NAME}false"
            )
        deadline_reached = deadline.group(1) == _DEADLINE_TRUE
        if reason == OMPLTerminationReason.TIME_LIMIT and not deadline_reached:
            raise TimeLimitWithoutDeadlineError(
                f"entry {entry!r}: TIME_LIMIT means the solve ran to its deadline, "
                f"so it needs {_DEADLINE_FIELD_NAME}{_DEADLINE_TRUE}"
            )
        return cls(reason=reason, deadline_reached=deadline_reached)


def parse_segment_terminations(message: str) -> list[SegmentTermination]:
    """How every planned segment of a successful solve ended.

    A failed solve's message names an entry too, but a failed solve returned no exact solution,
    so its entry names no criterion met: it is never returned.

    Args:
        message: `PlannerResponse.message` of `OMPLMotionPlanner.solve`, or the OMPL node's
            `status_message` through the task composer.

    Returns:
        One `SegmentTermination` per planned segment, in order. Never empty.

    Raises:
        TerminationReasonMissingError: The message is not a success form that names an entry.
        TerminationEntryMalformedError: An entry is not one or two space-separated fields.
        TerminationReasonUnknownError: An entry's token names no `OMPLTerminationReason`.
        DeadlineReachedFieldError: An entry's `deadline_reached` field is missing or invalid.
        TimeLimitWithoutDeadlineError: An entry is TIME_LIMIT with `deadline_reached=false`.
    """
    match = _SUCCESS_WITH_REASONS.match(message)
    if match is None:
        raise TerminationReasonMissingError(f"{_describe_form(message)}: {message!r}")
    return [SegmentTermination.build(entry) for entry in match.group(1).split(_ENTRY_SEPARATOR)]


def parse_termination_reasons(message: str) -> list[OMPLTerminationReason]:
    """The reason of every planned segment of a successful solve, without the deadline facts.

    For callers that judge the criterion met only; `parse_segment_terminations` keeps both.

    Args:
        message: As `parse_segment_terminations`.

    Returns:
        One reason per planned segment, in order. Never empty.

    Raises:
        TerminationReasonMissingError: As `parse_segment_terminations`.
        TerminationEntryMalformedError: As `parse_segment_terminations`.
        TerminationReasonUnknownError: As `parse_segment_terminations`.
        DeadlineReachedFieldError: As `parse_segment_terminations`.
        TimeLimitWithoutDeadlineError: As `parse_segment_terminations`.
    """
    return [segment.reason for segment in parse_segment_terminations(message)]


def _describe_form(message: str) -> str:
    if message.startswith(_FAILURE_PREFIX):
        return "failure form, a failed solve has no termination reason"
    if message == _SUCCESS_WITHOUT_REASONS:
        return "success form without a reason, no segment was planned"
    return "not a message of OMPLMotionPlanner.solve"
