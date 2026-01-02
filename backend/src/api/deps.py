"""FastAPI dependencies for authentication and database."""

from typing import Optional
from fastapi import Depends, HTTPException, status
from fastapi.security import HTTPBearer, HTTPAuthorizationCredentials
from sqlalchemy.ext.asyncio import AsyncSession
from sqlalchemy import select

from src.core.database import async_session_maker
from src.core.security import decode_access_token
from src.models.db_models import User, Session as DBSession

# OAuth2 scheme for bearer token
security = HTTPBearer()


async def get_db() -> AsyncSession:
    """
    Dependency to get database session for FastAPI routes.

    Usage:
        async def my_route(db: AsyncSession = Depends(get_db)):
            ...
    """
    async with async_session_maker() as session:
        try:
            yield session
        finally:
            await session.close()


async def get_current_user(
    credentials: HTTPAuthorizationCredentials = Depends(security),
    db: AsyncSession = Depends(get_db)
) -> User:
    """
    Dependency to get the currently authenticated user from JWT token.

    Validates the JWT token, checks if the session is still valid,
    and returns the User object.

    Raises:
        HTTPException 401: If token is invalid, expired, or user not found

    Usage:
        async def protected_route(current_user: User = Depends(get_current_user)):
            ...
    """
    credentials_exception = HTTPException(
        status_code=status.HTTP_401_UNAUTHORIZED,
        detail="Could not validate credentials",
        headers={"WWW-Authenticate": "Bearer"},
    )

    try:
        # Decode JWT token
        token = credentials.credentials
        payload = decode_access_token(token)
        user_id: str = payload.get("sub")
        session_id: str = payload.get("session_id")

        if user_id is None or session_id is None:
            raise credentials_exception

    except Exception:
        raise credentials_exception

    # Check if session exists and is not expired
    stmt = select(DBSession).where(
        DBSession.id == session_id,
        DBSession.user_id == user_id
    )
    result = await db.execute(stmt)
    session = result.scalar_one_or_none()

    if session is None:
        raise HTTPException(
            status_code=status.HTTP_401_UNAUTHORIZED,
            detail="Session not found or expired",
            headers={"WWW-Authenticate": "Bearer"},
        )

    # Check if session has expired
    from datetime import datetime
    if session.expires_at < datetime.utcnow():
        raise HTTPException(
            status_code=status.HTTP_401_UNAUTHORIZED,
            detail="Session expired",
            headers={"WWW-Authenticate": "Bearer"},
        )

    # Get user
    stmt = select(User).where(User.id == user_id)
    result = await db.execute(stmt)
    user = result.scalar_one_or_none()

    if user is None:
        raise credentials_exception

    return user


async def get_optional_user(
    credentials: Optional[HTTPAuthorizationCredentials] = Depends(HTTPBearer(auto_error=False)),
    db: AsyncSession = Depends(get_db)
) -> Optional[User]:
    """
    Dependency to optionally get the currently authenticated user.

    Returns None if no valid token is provided instead of raising an error.
    Useful for endpoints that can work with or without authentication.

    Usage:
        async def optional_auth_route(current_user: Optional[User] = Depends(get_optional_user)):
            if current_user:
                # User is authenticated
                ...
            else:
                # Anonymous user
                ...
    """
    if credentials is None:
        return None

    try:
        return await get_current_user(credentials, db)
    except HTTPException:
        return None
