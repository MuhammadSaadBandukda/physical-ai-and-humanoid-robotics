"""Database connection and session management."""

from sqlalchemy.ext.asyncio import AsyncSession, create_async_engine, async_sessionmaker
from sqlalchemy.pool import NullPool
from src.core.config import settings
from urllib.parse import urlparse, urlunparse

# Create async engine with connection pooling
# Parse URL and remove query parameters (sslmode, channel_binding) as asyncpg handles SSL via connect_args
parsed_url = urlparse(settings.database_url)
clean_url = urlunparse((
    parsed_url.scheme,
    parsed_url.netloc,
    parsed_url.path,
    '',  # params
    '',  # query - remove this
    ''   # fragment
))

database_url = clean_url.replace("postgresql://", "postgresql+asyncpg://")

engine = create_async_engine(
    database_url,
    echo=settings.debug,
    future=True,
    pool_size=5,
    max_overflow=20,
    pool_pre_ping=True
    # Neon enforces SSL by default, no need to specify in connect_args
)

# Create async session factory
async_session_maker = async_sessionmaker(
    engine,
    class_=AsyncSession,
    expire_on_commit=False,
    autocommit=False,
    autoflush=False
)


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


async def init_db():
    """Initialize database tables."""
    from src.models.db_models import Base

    async with engine.begin() as conn:
        await conn.run_sync(Base.metadata.create_all)


async def close_db():
    """Close database connection."""
    await engine.dispose()
