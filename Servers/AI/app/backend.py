"""Forward follow requests to its separate model service."""

import httpx


class BackendError(Exception):
    def __init__(self, status_code: int, detail: str):
        self.status_code = status_code
        self.detail = detail
        super().__init__(detail)


async def call_backend(base_url: str, path: str, payload: dict, timeout: float) -> dict:
    try:
        async with httpx.AsyncClient(timeout=timeout) as client:
            response = await client.post(base_url.rstrip("/") + path, json=payload)
    except httpx.RequestError as exc:
        raise BackendError(503, "Model service is unavailable") from exc
    if response.status_code == 429:
        raise BackendError(429, "Model service is busy")
    if response.status_code in (400, 422):
        raise BackendError(response.status_code, "Invalid model request")
    if response.status_code >= 400:
        raise BackendError(502, "Model service rejected the request")
    try:
        result = response.json()
    except (ValueError, UnicodeError) as exc:
        raise BackendError(502, "Model service returned invalid JSON") from exc
    if not isinstance(result, dict):
        raise BackendError(502, "Model service response must be a JSON object")
    return result
