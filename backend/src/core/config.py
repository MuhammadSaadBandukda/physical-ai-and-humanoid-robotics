"""Application configuration"""

import os
from pathlib import Path
from pydantic_settings import BaseSettings


class Settings(BaseSettings):
    """Application settings loaded from environment variables"""

    app_name: str = "Physical AI Textbook Backend"
    debug: bool = False
    database_url: str = "postgresql://postgres:postgres@localhost:5432/physical_ai"
    qdrant_url: str = "http://localhost:6333"
    qdrant_api_key: str = ""
    qdrant_collection: str = "textbook_chunks"
    cohere_api_key: str = ""
    gemini_api_key: str = ""

    # Authentication settings
    auth_secret: str
    auth_token_expire_days: int = 7
    bcrypt_rounds: int = 12

    class Config:
        env_file = str(Path(__file__).parent.parent.parent.parent / ".env")
        case_sensitive = False
        extra = "ignore"


settings = Settings()
