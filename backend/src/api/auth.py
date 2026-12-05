"""Authentication endpoints for signup, login, and logout."""

from datetime import datetime, timedelta
from typing import Optional
from fastapi import APIRouter, Depends, HTTPException, status, Request
from sqlalchemy.ext.asyncio import AsyncSession
from sqlalchemy import select
from pydantic import BaseModel, EmailStr, Field
import uuid

from src.api.deps import get_db, get_current_user
from src.core.security import hash_password, verify_password, create_access_token
from src.core.config import settings
from src.models.db_models import User, Account, Session as DBSession

router = APIRouter()


# Request/Response Schemas
class SignupRequest(BaseModel):
    """Request schema for user signup."""
    email: EmailStr
    password: str = Field(..., min_length=8, description="Password must be at least 8 characters")
    full_name: str = Field(..., min_length=1, max_length=255)
    hardware_profile: str = Field(..., pattern="^(rtx|jetson)$", description="Must be 'rtx' or 'jetson'")


class LoginRequest(BaseModel):
    """Request schema for user login."""
    email: EmailStr
    password: str


class AuthResponse(BaseModel):
    """Response schema for authentication endpoints."""
    user: dict
    token: str


class LogoutResponse(BaseModel):
    """Response schema for logout endpoint."""
    success: bool
    message: str


@router.post("/signup", response_model=AuthResponse, status_code=status.HTTP_201_CREATED)
async def signup(
    request: SignupRequest,
    http_request: Request,
    db: AsyncSession = Depends(get_db)
) -> AuthResponse:
    """
    Register a new user account.

    Creates a new user, account (with hashed password), and session.
    Returns the user object and JWT access token.

    Raises:
        HTTPException 409: If email is already registered
        HTTPException 400: If validation fails
    """
    # Check if email already exists
    stmt = select(User).where(User.email == request.email)
    result = await db.execute(stmt)
    existing_user = result.scalar_one_or_none()

    if existing_user:
        raise HTTPException(
            status_code=status.HTTP_409_CONFLICT,
            detail="Email already registered"
        )

    # Create user
    user = User(
        id=uuid.uuid4(),
        email=request.email,
        name=request.full_name,
        hardware_profile=request.hardware_profile,
        email_verified=None,
        image=None,
        created_at=datetime.utcnow(),
        updated_at=datetime.utcnow()
    )
    db.add(user)

    # Create account with hashed password
    hashed_pw = hash_password(request.password)
    account = Account(
        id=uuid.uuid4(),
        user_id=user.id,
        account_id=request.email,
        provider_id="credential",
        password=hashed_pw,
        created_at=datetime.utcnow(),
        updated_at=datetime.utcnow()
    )
    db.add(account)

    # Create session
    session_id = uuid.uuid4()
    expires_at = datetime.utcnow() + timedelta(days=settings.auth_token_expire_days)

    session = DBSession(
        id=session_id,
        user_id=user.id,
        token="",  # Will be set after JWT generation
        expires_at=expires_at,
        ip_address=http_request.client.host if http_request.client else None,
        user_agent=http_request.headers.get("user-agent"),
        created_at=datetime.utcnow(),
        updated_at=datetime.utcnow()
    )

    # Generate JWT token with user_id and session_id
    token = create_access_token(
        data={"sub": str(user.id), "session_id": str(session_id)},
        expires_delta=timedelta(days=settings.auth_token_expire_days)
    )

    session.token = token
    db.add(session)

    # Commit all changes
    await db.commit()
    await db.refresh(user)

    return AuthResponse(
        user={
            "id": str(user.id),
            "email": user.email,
            "name": user.name,
            "hardware_profile": user.hardware_profile,
            "created_at": user.created_at.isoformat()
        },
        token=token
    )


@router.post("/login", response_model=AuthResponse)
async def login(
    request: LoginRequest,
    http_request: Request,
    db: AsyncSession = Depends(get_db)
) -> AuthResponse:
    """
    Authenticate user and create new session.

    Validates email/password credentials and returns a JWT access token.

    Raises:
        HTTPException 401: If credentials are invalid
    """
    # Find user by email
    stmt = select(User).where(User.email == request.email)
    result = await db.execute(stmt)
    user = result.scalar_one_or_none()

    if not user:
        raise HTTPException(
            status_code=status.HTTP_401_UNAUTHORIZED,
            detail="Invalid email or password"
        )

    # Get account and verify password
    stmt = select(Account).where(
        Account.user_id == user.id,
        Account.provider_id == "credential"
    )
    result = await db.execute(stmt)
    account = result.scalar_one_or_none()

    if not account or not verify_password(request.password, account.password):
        raise HTTPException(
            status_code=status.HTTP_401_UNAUTHORIZED,
            detail="Invalid email or password"
        )

    # Create new session
    session_id = uuid.uuid4()
    expires_at = datetime.utcnow() + timedelta(days=settings.auth_token_expire_days)

    # Generate JWT token
    token = create_access_token(
        data={"sub": str(user.id), "session_id": str(session_id)},
        expires_delta=timedelta(days=settings.auth_token_expire_days)
    )

    session = DBSession(
        id=session_id,
        user_id=user.id,
        token=token,
        expires_at=expires_at,
        ip_address=http_request.client.host if http_request.client else None,
        user_agent=http_request.headers.get("user-agent"),
        created_at=datetime.utcnow(),
        updated_at=datetime.utcnow()
    )
    db.add(session)

    await db.commit()

    return AuthResponse(
        user={
            "id": str(user.id),
            "email": user.email,
            "name": user.name,
            "hardware_profile": user.hardware_profile,
            "created_at": user.created_at.isoformat()
        },
        token=token
    )


@router.delete("/logout", response_model=LogoutResponse)
async def logout(
    current_user: User = Depends(get_current_user),
    db: AsyncSession = Depends(get_db)
) -> LogoutResponse:
    """
    Logout user by expiring their current session.

    Requires valid JWT token in Authorization header.

    Returns:
        Success message
    """
    # Get all active sessions for this user and expire them
    # (In production, you might want to expire only the current session)
    stmt = select(DBSession).where(
        DBSession.user_id == current_user.id,
        DBSession.expires_at > datetime.utcnow()
    )
    result = await db.execute(stmt)
    sessions = result.scalars().all()

    # Expire all sessions
    for session in sessions:
        session.expires_at = datetime.utcnow()
        session.updated_at = datetime.utcnow()

    await db.commit()

    return LogoutResponse(
        success=True,
        message="Successfully logged out"
    )


@router.get("/me")
async def get_current_user_info(
    current_user: User = Depends(get_current_user)
) -> dict:
    """
    Get current authenticated user's information.

    Requires valid JWT token in Authorization header.

    Returns:
        User profile information
    """
    return {
        "id": str(current_user.id),
        "email": current_user.email,
        "name": current_user.name,
        "hardware_profile": current_user.hardware_profile,
        "email_verified": current_user.email_verified.isoformat() if current_user.email_verified else None,
        "image": current_user.image,
        "created_at": current_user.created_at.isoformat(),
        "updated_at": current_user.updated_at.isoformat()
    }
