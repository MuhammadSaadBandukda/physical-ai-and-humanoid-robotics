"""Main FastAPI application"""

import sys
from pathlib import Path

# Add backend directory to path for imports
sys.path.insert(0, str(Path(__file__).parent.parent.parent))

from fastapi import FastAPI, HTTPException, Depends
from fastapi.middleware.cors import CORSMiddleware
from contextlib import asynccontextmanager
from sqlalchemy.ext.asyncio import AsyncSession
from src.core.config import settings
from src.models.schemas import HealthResponse, ChatRequest, ChatResponse
from src.rag.pipeline import RAGPipeline
from src.api import auth
from src.api.deps import get_db, get_current_user
from src.models.db_models import User, ChatHistory
import uuid

# Initialize Qdrant client and RAG pipeline
qdrant_client = None
rag_pipeline = None


@asynccontextmanager
async def lifespan(app: FastAPI):
    """Manage application lifecycle"""
    global qdrant_client, rag_pipeline
    try:
        from qdrant_client import QdrantClient

        qdrant_client = QdrantClient(url=settings.qdrant_url)
        print("Connected to Qdrant")
    except Exception as e:
        print(f"Warning: Could not connect to Qdrant: {e}")

    try:
        rag_pipeline = RAGPipeline()
        print("RAG pipeline initialized")
    except Exception as e:
        print(f"Warning: Could not initialize RAG pipeline: {e}")

    yield
    # Cleanup if needed
    if qdrant_client:
        qdrant_client = None
    if rag_pipeline:
        rag_pipeline = None


app = FastAPI(
    title=settings.app_name,
    description="Backend API for Physical AI & Humanoid Robotics Textbook",
    version="0.1.0",
    lifespan=lifespan,
)

# Configure CORS
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Include authentication routes
app.include_router(auth.router, prefix="/api/auth", tags=["authentication"])


@app.get("/health", response_model=HealthResponse)
async def health_check() -> HealthResponse:
    """Health check endpoint

    Returns:
        Status of the application and its dependencies
    """
    db_status = "ok"
    qdrant_status = "ok"

    # Check database connection (simplified)
    try:
        # In a real implementation, this would query the database
        pass
    except Exception as e:
        db_status = f"error: {str(e)}"

    # Check Qdrant connection
    try:
        if qdrant_client:
            qdrant_client.get_collections()
        else:
            qdrant_status = "not connected"
    except Exception as e:
        qdrant_status = f"error: {str(e)}"

    return HealthResponse(
        status="ok" if db_status == "ok" and qdrant_status == "ok" else "degraded",
        database=db_status,
        qdrant=qdrant_status,
    )


@app.post("/api/chat", response_model=ChatResponse)
async def chat(
    request: ChatRequest,
    current_user: User = Depends(get_current_user),
    db: AsyncSession = Depends(get_db)
) -> ChatResponse:
    """Chat endpoint with RAG retrieval (requires authentication)

    Args:
        request: Chat request with user query
        current_user: Authenticated user (from JWT token)
        db: Database session

    Returns:
        Chat response with answer and sources
    """
    if not request.query.strip():
        raise HTTPException(status_code=400, detail="Query cannot be empty")

    try:
        if not rag_pipeline:
            raise HTTPException(status_code=503, detail="RAG pipeline not initialized")

        # Use RAG pipeline to answer question
        result = rag_pipeline.answer_question(request.query, top_k=5)

        if not result["success"]:
            raise HTTPException(status_code=500, detail=result["answer"])

        # Store chat history in database
        chat_record = ChatHistory(
            id=uuid.uuid4(),
            user_id=current_user.id,
            query=request.query,
            response=result["answer"],
            sources=result["sources"]  # Store as JSON
        )
        db.add(chat_record)
        await db.commit()

        return ChatResponse(
            answer=result["answer"],
            sources=[
                {
                    "title": source.get("title", "Unknown"),
                    "module": source.get("module", "Unknown"),
                    "excerpt": source.get("text", ""),
                    "score": source.get("score", 0),
                }
                for source in result["sources"]
            ],
        )

    except HTTPException:
        raise
    except Exception as e:
        raise HTTPException(status_code=500, detail=f"Error processing question: {str(e)}")


@app.get("/api/users/me")
async def get_user_profile(current_user: User = Depends(get_current_user)):
    """Get current authenticated user's profile

    Requires JWT token in Authorization header.

    Returns:
        User profile information
    """
    return {
        "id": str(current_user.id),
        "email": current_user.email,
        "name": current_user.name,
        "hardware_profile": current_user.hardware_profile,
        "created_at": current_user.created_at.isoformat() if current_user.created_at else None,
    }


if __name__ == "__main__":
    import uvicorn

    uvicorn.run(app, host="0.0.0.0", port=8000)
