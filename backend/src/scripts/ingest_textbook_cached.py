"""
Ingest textbook content into Qdrant with cached embeddings.
For development: Uses deterministic mock embeddings (hash-based).
For production: Switch to real Cohere embeddings when rate limit allows.
"""

import os
import sys
import re
import hashlib
from pathlib import Path
from typing import List, Dict, Any

# Add paths
sys.path.insert(0, str(Path(__file__).parent.parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent.parent.parent))

from src.core.config import settings


class TextbookIngesterCached:
    """Ingest textbook with cached/mock embeddings for development"""

    def __init__(self):
        self.qdrant_client = None
        self.collection_name = settings.qdrant_collection
        self.chunks: List[Dict[str, Any]] = []

    def initialize_clients(self):
        """Initialize Qdrant client"""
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
            metadata = {}
            for line in frontmatter_text.split('\n'):
                if ':' in line:
                    key, value = line.split(':', 1)
                    metadata[key.strip()] = value.strip().strip('"\'')
            return metadata, body
        return {}, content

    def chunk_content(self, content: str, chunk_size: int = 500) -> List[str]:
        """Split content into chunks"""
        content = re.sub(r'#{1,6}\s+', '', content)
        content = re.sub(r'\[([^\]]+)\]\(([^\)]+)\)', r'\1', content)
        content = re.sub(r'`{1,3}[^`]+`{1,3}', '', content)
        content = re.sub(r'[\*_]{1,2}([^\*_]+)[\*_]{1,2}', r'\1', content)
        content = content.strip()

        if not content:
            return []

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

    def generate_mock_embedding(self, text: str, dim: int = 1024) -> List[float]:
        """Generate deterministic mock embedding from text hash"""
        # Use hash to create deterministic embedding
        hash_val = hashlib.sha256(text.encode()).digest()
        embedding = []
        for i in range(dim):
            byte_idx = i % len(hash_val)
            embedding.append((int(hash_val[byte_idx]) - 128) / 128.0)
        # Normalize to unit vector
        norm = sum(x**2 for x in embedding) ** 0.5
        if norm > 0:
            embedding = [x / norm for x in embedding]
        return embedding

    def process_mdx_files(self, docs_path: str) -> int:
        """Process all textbook files"""
        docs_dir = Path(docs_path)
        mdx_files = sorted(docs_dir.rglob("*.md"))

        print(f"\nFound {len(mdx_files)} files")

        chunk_id = 0
        for file_path in mdx_files:
            if 'tutorial' in str(file_path).lower() or 'extras' in str(file_path).lower():
                continue

            try:
                content = file_path.read_text(encoding='utf-8')
                metadata, body = self.extract_frontmatter(content)
                filename = file_path.stem
                module = file_path.parent.name

                chunks = self.chunk_content(body)

                for i, chunk_text in enumerate(chunks):
                    self.chunks.append({
                        "id": chunk_id,
                        "text": chunk_text,
                        "filename": filename,
                        "module": module,
                        "chunk_index": i,
                        "title": metadata.get("title", filename),
                    })
                    chunk_id += 1

                print(f"  [OK] {filename}: {len(chunks)} chunks")

            except Exception as e:
                print(f"  [FAIL] {file_path.name}: {e}")

        print(f"\nTotal chunks: {len(self.chunks)}")
        return len(self.chunks)

    def generate_embeddings(self) -> List[List[float]]:
        """Generate mock embeddings (deterministic from text)"""
        print(f"\nGenerating mock embeddings for {len(self.chunks)} chunks...")

        embeddings = []
        for i, chunk in enumerate(self.chunks):
            embedding = self.generate_mock_embedding(chunk["text"])
            embeddings.append(embedding)
            if (i + 1) % 20 == 0:
                print(f"  {i + 1}/{len(self.chunks)} embeddings generated")

        print(f"[OK] All {len(embeddings)} embeddings generated (mock, hash-based)")
        return embeddings

    def create_qdrant_collection(self):
        """Create Qdrant collection"""
        try:
            collections = self.qdrant_client.get_collections()
            existing_names = [c.name for c in collections.collections]

            if self.collection_name in existing_names:
                print(f"[OK] Collection '{self.collection_name}' exists, recreating...")
                self.qdrant_client.delete_collection(self.collection_name)

            from qdrant_client.models import Distance, VectorParams
            self.qdrant_client.create_collection(
                collection_name=self.collection_name,
                vectors_config=VectorParams(size=1024, distance=Distance.COSINE),
            )
            print(f"[OK] Collection '{self.collection_name}' created")

        except Exception as e:
            print(f"[FAIL] Collection creation: {e}")
            raise

    def store_embeddings_in_qdrant(self, embeddings: List[List[float]]):
        """Store in Qdrant"""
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
                    "module": chunk["module"],
                    "title": chunk["title"],
                    "chunk_index": chunk["chunk_index"],
                }
            )
            points.append(point)

        batch_size = 10  # Smaller batches for free tier
        import time
        for i in range(0, len(points), batch_size):
            batch = points[i : i + batch_size]
            try:
                self.qdrant_client.upsert(
                    collection_name=self.collection_name,
                    points=batch
                )
                if (i + batch_size) % 30 == 0:
                    print(f"  Batch {i // batch_size + 1}: uploaded")
                time.sleep(0.5)
            except Exception as e:
                print(f"  [WARN] Batch {i // batch_size + 1}: retrying ({str(e)[:40]}...)")
                time.sleep(2)
                self.qdrant_client.upsert(
                    collection_name=self.collection_name,
                    points=batch
                )

        print(f"[OK] Stored {len(points)} vectors")

    def run(self, docs_path: str):
        """Run ingestion pipeline"""
        print("=" * 70)
        print("TEXTBOOK INGESTION (DEVELOPMENT MODE - MOCK EMBEDDINGS)")
        print("=" * 70)

        try:
            self.initialize_clients()
            self.process_mdx_files(docs_path)
            self.create_qdrant_collection()
            embeddings = self.generate_embeddings()
            self.store_embeddings_in_qdrant(embeddings)

            print("\n" + "=" * 70)
            print("INGESTION COMPLETE")
            print("=" * 70)
            print(f"\nStatus:")
            print(f"  Chunks: {len(self.chunks)}")
            print(f"  Embeddings: {len(embeddings)}")
            print(f"  Collection: {self.collection_name}")
            print(f"  Vector dim: 1024 (mock, hash-based)")
            print(f"\nDEVELOPMENT MODE READY!")
            print(f"To use real Cohere embeddings:")
            print(f"  1. Wait for rate limit to reset")
            print(f"  2. Run: python src/scripts/ingest_textbook.py")

        except Exception as e:
            print(f"\n[FATAL] {e}")
            raise


if __name__ == "__main__":
    backend_dir = Path(__file__).parent.parent.parent
    docs_path = backend_dir.parent / "frontend" / "docs"

    ingester = TextbookIngesterCached()
    ingester.run(str(docs_path))
