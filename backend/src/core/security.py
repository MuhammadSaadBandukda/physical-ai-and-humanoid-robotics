"""Password hashing and JWT token utilities for authentication."""

from datetime import datetime, timedelta
from typing import Any, Dict, Optional

import bcrypt
from jose import JWTError, jwt
from passlib.context import CryptContext

from src.core.config import settings

# Password hashing context
pwd_context = CryptContext(schemes=["bcrypt"], deprecated="auto")


def hash_password(password: str) -> str:
    """
    Hash a password using bcrypt with configured rounds.

    Args:
        password: Plain text password to hash

    Returns:
        Bcrypt hash of the password
    """
    return bcrypt.hashpw(
        password.encode("utf-8"),
        bcrypt.gensalt(rounds=settings.bcrypt_rounds)
    ).decode("utf-8")


def verify_password(plain_password: str, hashed_password: str) -> bool:
    """
    Verify a plain text password against a bcrypt hash.

    Args:
        plain_password: Plain text password to verify
        hashed_password: Bcrypt hash to verify against

    Returns:
        True if password matches, False otherwise
    """
    try:
        return bcrypt.checkpw(
            plain_password.encode("utf-8"),
            hashed_password.encode("utf-8")
        )
    except Exception:
        return False


def create_access_token(
    data: Dict[str, Any],
    expires_delta: Optional[timedelta] = None
) -> str:
    """
    Create a JWT access token.

    Args:
        data: Dictionary of claims to encode in token
        expires_delta: Optional custom expiration time

    Returns:
        Encoded JWT token
    """
    to_encode = data.copy()

    if expires_delta:
        expire = datetime.utcnow() + expires_delta
    else:
        expire = datetime.utcnow() + timedelta(days=settings.auth_token_expire_days)

    to_encode.update({"exp": expire})

    encoded_jwt = jwt.encode(
        to_encode,
        settings.auth_secret,
        algorithm="HS256"
    )

    return encoded_jwt


def decode_access_token(token: str) -> Dict[str, Any]:
    """
    Decode and verify a JWT access token.

    Args:
        token: JWT token to decode

    Returns:
        Dictionary of decoded claims

    Raises:
        JWTError: If token is invalid or expired
    """
    try:
        payload = jwt.decode(
            token,
            settings.auth_secret,
            algorithms=["HS256"]
        )
        return payload
    except JWTError as e:
        raise JWTError(f"Token validation failed: {str(e)}")


def create_password_reset_token(email: str, expires_delta: timedelta = timedelta(hours=24)) -> str:
    """
    Create a password reset token (for future use).

    Args:
        email: User email for password reset
        expires_delta: Custom expiration time for reset token

    Returns:
        Encoded JWT reset token
    """
    expire = datetime.utcnow() + expires_delta
    data = {
        "sub": email,
        "purpose": "password-reset",
        "exp": expire
    }
    return jwt.encode(
        data,
        settings.auth_secret,
        algorithm="HS256"
    )


def verify_password_reset_token(token: str) -> Optional[str]:
    """
    Verify a password reset token and extract email (for future use).

    Args:
        token: Password reset token to verify

    Returns:
        Email address if token is valid, None otherwise
    """
    try:
        payload = jwt.decode(
            token,
            settings.auth_secret,
            algorithms=["HS256"]
        )
        email: str = payload.get("sub")
        purpose: str = payload.get("purpose")

        if purpose == "password-reset" and email:
            return email
        return None
    except JWTError:
        return None
