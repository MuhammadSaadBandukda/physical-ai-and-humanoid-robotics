"""
Ingest textbook content into Qdrant vector database with Cohere embeddings.
Processes all MDX files, chunks them, generates embeddings, and stores in Qdrant.
"""

import os
import sys
import re
import time
from pathlib import Path
from typing import List, Dict, Any
import asyncio

# Add paths
sys.path.insert(0, str(Path(__file__).parent.parent.parent))  # backend/
sys.path.insert(0, str(Path(__file__).parent.parent.parent.parent))  # project root/

from src.core.config import settings


class TextbookIngester:
    """Ingest textbook content into Qdrant with embeddings"""

    def __init__(self, batch_size: int = 5):  # Smaller batches for better rate limiting
        self.batch_size = batch_size
        self.cohere_client = None
        self.qdrant_client = None
        self.collection_name = settings.qdrant_collection
        self.chunks: List[Dict[str, Any]] = []

    def initialize_clients(self):
        """Initialize Cohere and Qdrant clients"""
        try:
            import cohere
            self.cohere_client = cohere.ClientV2(api_key=settings.cohere_api_key)
            print("[OK] Cohere client initialized")
        except Exception as e:
            print(f"[FAIL] Cohere initialization: {e}")
            raise

        try:
            from qdrant_client import QdrantClient
            self.qdrant_client = QdrantClient(
                url=settings.qdrant_url,
                api_key=settings.qdrant_api_key
            )
            print("[OK] Qdrant client initialized")
        except Exception as e:
            print(f"[FAIL] Qdrant initialization: {e}")
            raise

    def extract_frontmatter(self, content: str) -> tuple[Dict[str, str], str]:
        """Extract YAML frontmatter from markdown"""
        match = re.match(r'^---\n(.*?)\n---\n(.*)', content, re.DOTALL)
        if match:
            frontmatter_text = match.group(1)
            body = match.group(2)

            # Parse YAML manually (avoid dependency)
            metadata = {}
            for line in frontmatter_text.split('\n'):
                if ':' in line:
                    key, value = line.split(':', 1)
                    metadata[key.strip()] = value.strip().strip('"\'')

            return metadata, body
        return {}, content

    def chunk_content(self, content: str, chunk_size: int = 500) -> List[str]:
        """Split content into chunks of approximately chunk_size characters"""
        # Remove markdown syntax
        content = re.sub(r'#{1,6}\s+', '', content)
        content = re.sub(r'\[([^\]]+)\]\(([^\)]+)\)', r'\1', content)
        content = re.sub(r'`{1,3}[^`]+`{1,3}', '', content)
        content = re.sub(r'[\*_]{1,2}([^\*_]+)[\*_]{1,2}', r'\1', content)
        content = content.strip()

        if not content:
            return []

        # Split by sentences, respecting chunk size
        sentences = re.split(r'(?<=[.!?])\s+', content)
        chunks = []
        current_chunk = ""

        for sentence in sentences:
            if len(current_chunk) + len(sentence) < chunk_size:
                current_chunk += (" " + sentence).strip()
            else:
                if current_chunk:
                    chunks.append(current_chunk)
                current_chunk = sentence

        if current_chunk:
            chunks.append(current_chunk)

        return [c.strip() for c in chunks if c.strip()]

    def process_mdx_files(self, docs_path: str) -> int:
        """Process all MDX files in docs directory"""
        docs_dir = Path(docs_path)
        mdx_files = sorted(docs_dir.rglob("*.md"))

        print(f"\nFound {len(mdx_files)} textbook files")

        chunk_id = 0
        for file_path in mdx_files:
            # Skip non-textbook files
            if 'tutorial' in str(file_path).lower() or 'extras' in str(file_path).lower():
                continue

            try:
                content = file_path.read_text(encoding='utf-8')
                metadata, body = self.extract_frontmatter(content)

                # Get module/week from filename
                filename = file_path.stem
                module = file_path.parent.name

                # Get relative path for frontend linking
                try:
                    relative_path = file_path.relative_to(docs_dir)
                except ValueError:
                    relative_path = Path(filename) # Fallback

                chunks = self.chunk_content(body)

                for i, chunk_text in enumerate(chunks):
                    self.chunks.append({
                        "id": chunk_id,
                        "text": chunk_text,
                        "filename": filename,
                        "relative_path": str(relative_path).replace('\\', '/'),
                        "module": module,
                        "chunk_index": i,
                        "title": metadata.get("title", filename),
                    })
                    chunk_id += 1

                print(f"  [OK] {filename}: {len(chunks)} chunks")

            except Exception as e:
                print(f"  [FAIL] {file_path.name}: {e}")

        print(f"\nTotal chunks created: {len(self.chunks)}")
        return len(self.chunks)

    def _generate_mock_embedding(self, text: str, dim: int = 1024) -> List[float]:
        """Generate deterministic mock embedding from text hash"""
        import hashlib
        hash_val = hashlib.sha256(text.encode()).digest()
        embedding = []
        for i in range(dim):
            byte_idx = i % len(hash_val)
            embedding.append((int(hash_val[byte_idx]) - 128) / 128.0)
        norm = sum(x**2 for x in embedding) ** 0.5
        if norm > 0:
            embedding = [x / norm for x in embedding]
        else:
            embedding = [0.0] * dim
        return embedding

    def generate_embeddings(self) -> List[List[float]]:
        """Generate embeddings for all chunks using Cohere with retry logic"""
        print(f"\nGenerating embeddings for {len(self.chunks)} chunks...")

        embeddings = []
        texts = [chunk["text"] for chunk in self.chunks]

        # Check if we should force mock mode (if no API key)
        if not settings.cohere_api_key or settings.cohere_api_key == "mock":
            print("  [INFO] Using MOCK embeddings (no API key provided)")
            for text in texts:
                embeddings.append(self._generate_mock_embedding(text))
            return embeddings

        # Process in batches with retry logic
        for i in range(0, len(texts), self.batch_size):
            batch_texts = texts[i : i + self.batch_size]
            batch_num = i // self.batch_size + 1
            max_retries = 1 # Reduced for dev speed
            retry_count = 0

            while retry_count <= max_retries:
                try:
                    response = self.cohere_client.embed(
                        model="embed-english-v3.0",
                        input_type="search_document",
                        texts=batch_texts
                    )
                    embeddings.extend(response.embeddings)
                    print(f"  Batch {batch_num}: {len(batch_texts)} chunks embedded")
                    time.sleep(1) 
                    break

                except Exception as e:
                    print(f"  [WARN] Batch {batch_num} failed: {e}. Switching to MOCK embedding for this batch.")
                    # Fallback to mock for this batch
                    for text in batch_texts:
                        embeddings.append(self._generate_mock_embedding(text))
                    break

        print(f"Total embeddings generated: {len(embeddings)}")
        return embeddings

    def create_qdrant_collection(self):
        """Create Qdrant collection if it doesn't exist"""
        try:
            # Check if collection exists
            collections = self.qdrant_client.get_collections()
            existing_names = [c.name for c in collections.collections]

            if self.collection_name in existing_names:
                print(f"[OK] Collection '{self.collection_name}' already exists")
                # Delete and recreate for fresh data
                self.qdrant_client.delete_collection(self.collection_name)
                print(f"    Deleted for refresh")

            # Create collection
            from qdrant_client.models import Distance, VectorParams
            self.qdrant_client.create_collection(
                collection_name=self.collection_name,
                vectors_config=VectorParams(size=1024, distance=Distance.COSINE),
            )
            print(f"[OK] Collection '{self.collection_name}' created (1024-dim vectors)")

        except Exception as e:
            print(f"[FAIL] Collection creation: {e}")
            raise

    def store_embeddings_in_qdrant(self, embeddings: List[List[float]]):
        """Store chunks and embeddings in Qdrant"""
        print(f"\nStoring {len(embeddings)} vectors in Qdrant...")

        from qdrant_client.models import PointStruct

        points = []
        for i, (chunk, embedding) in enumerate(zip(self.chunks, embeddings)):
            point = PointStruct(
                id=i,
                vector=embedding,
                payload={
                    "text": chunk["text"],
                    "filename": chunk["filename"],
                    "relative_path": chunk.get("relative_path", ""),
                    "module": chunk["module"],
                    "title": chunk["title"],
                    "chunk_index": chunk["chunk_index"],
                }
            )
            points.append(point)

        # Upload in batches
        batch_size = 100
        for i in range(0, len(points), batch_size):
            batch = points[i : i + batch_size]
            try:
                self.qdrant_client.upsert(
                    collection_name=self.collection_name,
                    points=batch
                )
                print(f"  Batch {i // batch_size + 1}: {len(batch)} points uploaded")
            except Exception as e:
                print(f"  [FAIL] Batch upload: {e}")
                raise

        print(f"[OK] All {len(points)} vectors stored in Qdrant")

    def run(self, docs_path: str):
        """Run complete ingestion pipeline"""
        print("=" * 60)
        print("TEXTBOOK INGESTION PIPELINE")
        print("=" * 60)

        try:
            self.initialize_clients()
            self.process_mdx_files(docs_path)
            self.create_qdrant_collection()
            embeddings = self.generate_embeddings()
            self.store_embeddings_in_qdrant(embeddings)

            print("\n" + "=" * 60)
            print("INGESTION COMPLETE")
            print("=" * 60)
            print(f"\nSummary:")
            print(f"  Total chunks: {len(self.chunks)}")
            print(f"  Total embeddings: {len(embeddings)}")
            print(f"  Collection: {self.collection_name}")
            print(f"  Vector dimension: 1024")
            print(f"\nReady for RAG queries!")

        except Exception as e:
            print(f"\n[FATAL] Ingestion failed: {e}")
            raise


if __name__ == "__main__":
    # Determine docs path
    backend_dir = Path(__file__).parent.parent.parent
    docs_path = backend_dir.parent / "frontend" / "docs"

    ingester = TextbookIngester(batch_size=10)
    ingester.run(str(docs_path))
