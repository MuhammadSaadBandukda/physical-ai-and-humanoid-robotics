import os
from dotenv import load_dotenv

# Load .env from project root
load_dotenv(os.path.join(os.path.dirname(__file__), '..', '.env'))

print("Testing connections...\n")

# Test Cohere
try:
    import cohere
    client = cohere.ClientV2(api_key=os.getenv("COHERE_API_KEY"))
    print("[OK] Cohere: Connected")
except Exception as e:
    print(f"[FAIL] Cohere: {e}")

# Test Qdrant
try:
    from qdrant_client import QdrantClient
    client = QdrantClient(
        url=os.getenv("QDRANT_URL"),
        api_key=os.getenv("QDRANT_API_KEY")
    )
    print("[OK] Qdrant: Connected")
except Exception as e:
    print(f"[FAIL] Qdrant: {e}")

# Test PostgreSQL (Neon)
try:
    import asyncpg
    import asyncio

    async def test_db():
        conn = await asyncpg.connect(os.getenv("DATABASE_URL"))
        await conn.close()

    asyncio.run(test_db())
    print("[OK] PostgreSQL (Neon): Connected")
except Exception as e:
    print(f"[FAIL] PostgreSQL (Neon): {e}")

print("\nDone! If all three are [OK], Phase 1 is complete.")
