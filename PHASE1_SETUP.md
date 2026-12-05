# Phase 1: Setup External Services

**Duration:** 1-2 hours
**Effort:** Mostly account creation and copying credentials

---

## Step 1: Set up LLM API (Choose One)

### OPTION A: Cohere (RECOMMENDED) ✅

**Best for:** Production-quality embeddings + LLM, excellent documentation

1. Go to: https://cohere.com/
2. Click "Sign Up" (top right)
3. Create account with email or Google/GitHub
4. Verify email
5. Go to Dashboard → API Keys (or https://dashboard.cohere.com/api-keys)
6. Copy your API key
7. Done!

**Your key will look like:**
```
30xxxxxxxxxxxxxx (alphanumeric, starts with "30" or similar)
```

**Pricing:**
- Free tier: $100 monthly credit (excellent for testing)
- Embeddings (embed-english-v3.0): ~$0.10 per 1M tokens
- LLM (command-r): ~$0.50 per 1M tokens
- Estimate: ~$1-2 for entire textbook + testing
- **Total for Phase 1: ~$2-5** ✅

**Why Cohere:**
- Best-in-class embeddings (optimized for semantic search)
- Strong language models (command-r-plus)
- Excellent documentation
- Python SDK fully supported
- $100 free credit (enough for months of testing)

### OPTION B: Google Gemini (FREE Alternative)

1. Go to: https://ai.google.dev
2. Click "Get API Key"
3. Sign in with Google account
4. Copy your API key
5. Done! (Completely free)

**Pricing:** $0 (completely free with good limits)

### OPTION C: OpenAI (Premium Option)

1. Go to: https://platform.openai.com/signup
2. Sign up and verify email
3. Create API key
4. Add payment method

**Pricing:** Similar to Cohere (~$1-5 for Phase 1)

---

## Step 2: Set up Qdrant (20 minutes)

### Option A: Qdrant Cloud (Recommended - Easiest)

1. Go to: https://qdrant.io
2. Click "Get Started" or "Sign up"
3. Create account with email/GitHub
4. Verify email
5. Create new cluster:
   - Name: `physical-ai-textbook` (or any name)
   - Region: Choose closest to you
   - Tier: Free (25 GB storage, more than enough)
6. Click "Create"
7. Once created, go to cluster settings
8. Copy the **API URL** and **API Key**

**Your credentials will look like:**
```
API URL: https://xxxxxxxx.qdrant.io
API Key: xxxxxxxxxxxxxxxx
```

### Option B: Local Qdrant (If you have Docker)

```bash
docker run -d -p 6333:6333 qdrant/qdrant

# Then use these settings:
QDRANT_URL=http://localhost:6333
QDRANT_API_KEY=not_needed_for_local
```

---

## Step 3: Set up Neon PostgreSQL (20 minutes)

1. Go to: https://neon.tech
2. Click "Sign up"
3. Sign up with email or GitHub
4. Verify email
5. Create new project:
   - Name: `physical-ai`
   - Region: Choose closest to you
   - Tier: Free (3 GB, more than enough)
6. Click "Create"
7. Once created, go to "Connection details"
8. Copy the **Connection String** (looks like below)

**Your connection string will look like:**
```
postgresql://user:password@host.neon.tech/dbname?sslmode=require
```

---

## Step 4: Create .env File

1. **Go to project root:**
   ```bash
   cd D:/Personal/GovHouse/GovHouseQ4/spec-kit-plus/spec-kit-claude/physical-ai-and-humanoid-robotics
   ```

2. **Create `.env` file:**
   ```bash
   touch .env
   ```
   (Or create it manually with your text editor)

3. **Add all credentials (using Cohere):**
   ```env
   # Cohere API (Recommended)
   COHERE_API_KEY=30xxxxxxxxxxxxxx

   # Alternative providers (comment out if not using)
   # GEMINI_API_KEY=AIzaSyDxxx...xxxxx
   # OPENAI_API_KEY=sk-proj-your-key-here

   # Qdrant Vector Database
   QDRANT_URL=https://xxxxxxxx.qdrant.io
   QDRANT_API_KEY=your-qdrant-api-key

   # PostgreSQL (Neon)
   DATABASE_URL=postgresql://user:password@host.neon.tech/dbname?sslmode=require

   # Development Settings
   DEBUG=true
   ENV=development
   LLM_PROVIDER=cohere  # Options: cohere, gemini, openai
   ```

4. **IMPORTANT: Add .env to .gitignore**
   ```bash
   echo ".env" >> .gitignore
   echo ".env.local" >> .gitignore
   ```
   (Don't commit credentials to GitHub!)

---

## Step 5: Update Backend Dependencies

1. **Open `backend/pyproject.toml`**

2. **Add these packages to `[tool.poetry.dependencies]`:**
   ```toml
   openai = "^1.0.0"
   python-jose = "^3.3.0"
   bcrypt = "^4.0.0"
   ```

3. **Full dependencies section should look like:**
   ```toml
   [tool.poetry.dependencies]
   python = "^3.10"
   fastapi = "^0.109.0"
   langchain = "^0.1.0"
   langchain-openai = "^0.0.2"
   langchain-community = "^0.0.10"
   uvicorn = "^0.27.0"
   qdrant-client = "^1.7.0"
   sqlalchemy = "^2.0.0"
   asyncpg = "^0.29.0"
   pydantic = "^2.0.0"
   pydantic-settings = "^2.0.0"
   python-multipart = "^0.0.6"
   openai = "^1.0.0"
   python-jose = "^3.3.0"
   bcrypt = "^4.0.0"
   ```

4. **Install dependencies with pip:**
   ```bash
   cd backend
   pip install openai python-jose bcrypt
   ```

---

## Step 6: Update Backend Configuration

1. **Open `backend/src/core/config.py`**

2. **Update it to read from .env:**
   ```python
   import os
   from pydantic_settings import BaseSettings

   class Settings(BaseSettings):
       """Application settings loaded from environment variables"""

       app_name: str = "Physical AI Textbook Backend"
       debug: bool = os.getenv("DEBUG", "false").lower() == "true"

       # Database
       database_url: str = os.getenv("DATABASE_URL", "postgresql://localhost/physical_ai")

       # Qdrant
       qdrant_url: str = os.getenv("QDRANT_URL", "http://localhost:6333")
       qdrant_api_key: str = os.getenv("QDRANT_API_KEY", "")
       qdrant_collection: str = "textbook_chunks"

       # OpenAI
       openai_api_key: str = os.getenv("OPENAI_API_KEY", "")

       class Config:
           env_file = ".env"
           case_sensitive = False

   settings = Settings()
   ```

---

## Step 7: Test Connections

1. **Create test script `test_connections.py` in backend root:**
   ```python
   import os
   from dotenv import load_dotenv

   # Load .env
   load_dotenv()

   print("Testing connections...")
   print()

   # Test OpenAI
   try:
       from openai import OpenAI
       client = OpenAI(api_key=os.getenv("OPENAI_API_KEY"))
       response = client.models.list()
       print("✅ OpenAI: Connected")
       print(f"   Available models: {len(response.data)}")
   except Exception as e:
       print(f"❌ OpenAI: {e}")
   print()

   # Test Qdrant
   try:
       from qdrant_client import QdrantClient
       client = QdrantClient(
           url=os.getenv("QDRANT_URL"),
           api_key=os.getenv("QDRANT_API_KEY")
       )
       collections = client.get_collections()
       print("✅ Qdrant: Connected")
       print(f"   Collections: {collections.collection_names if hasattr(collections, 'collection_names') else 'N/A'}")
   except Exception as e:
       print(f"❌ Qdrant: {e}")
   print()

   # Test PostgreSQL
   try:
       import asyncpg
       import asyncio

       async def test_db():
           conn = await asyncpg.connect(os.getenv("DATABASE_URL"))
           await conn.close()
           return True

       asyncio.run(test_db())
       print("✅ PostgreSQL: Connected")
   except Exception as e:
       print(f"❌ PostgreSQL: {e}")
   print()

   print("Done! If all three are green, you're ready for Phase 2.")
   ```

2. **Run the test:**
   ```bash
   cd backend
   pip install python-dotenv
   python test_connections.py
   ```

3. **Expected output:**
   ```
   ✅ OpenAI: Connected
   ✅ Qdrant: Connected
   ✅ PostgreSQL: Connected
   ```

---

## Checklist

- [ ] OpenAI API key obtained
- [ ] Qdrant cluster created and credentials copied
- [ ] Neon PostgreSQL database created and connection string copied
- [ ] `.env` file created with all credentials
- [ ] `.env` added to `.gitignore`
- [ ] `pyproject.toml` updated with new dependencies
- [ ] New packages installed (`openai`, `python-jose`, `bcrypt`)
- [ ] `config.py` updated to read from `.env`
- [ ] Test script created and all connections pass ✅

---

## Troubleshooting

**OpenAI API key not working:**
- Make sure you copied the full key (starts with `sk-`)
- Check that you're using a secret key, not a public one
- Verify your account has credits or payment method set up

**Qdrant connection fails:**
- If using cloud, make sure API key is correct
- Check that URL includes `https://`
- Whitelist your IP in Qdrant dashboard (if required)

**PostgreSQL connection fails:**
- Make sure connection string has `?sslmode=require` at the end
- Check that you're using the correct region/host
- Verify password doesn't have special characters (or is URL-encoded)

**Dependencies won't install:**
- Make sure you're in the `backend` directory
- Try: `pip install --upgrade pip setuptools wheel`
- Then retry: `pip install openai python-jose bcrypt`

---

## Next Steps After Phase 1

Once all tests pass ✅:

1. **Phase 2a (2-4 hours):** Generate embeddings for textbook content
2. **Phase 2b (4-6 hours):** Wire RAG pipeline to /api/chat
3. **Phase 3 (3-5 days):** Implement authentication

**Estimated completion:** 1-2 weeks total

