"""
RAG Pipeline: Complete Retrieval-Augmented Generation service.
Handles query embedding, Qdrant retrieval, and LLM generation with Cohere.
"""

import hashlib
from typing import List, Dict, Optional
from src.core.config import settings
from src.rag.retrieval import RAGRetrievalService


class RAGPipeline:
    """Complete RAG pipeline for question answering with textbook context"""

    def __init__(self):
        """Initialize RAG pipeline with Cohere and Qdrant"""
        self.cohere_client = None
        self.retrieval_service = RAGRetrievalService(
            qdrant_url=settings.qdrant_url,
            qdrant_api_key=settings.qdrant_api_key,
            collection_name=settings.qdrant_collection
        )
        self._init_cohere()

    def _init_cohere(self):
        """Initialize Cohere client"""
        try:
            if settings.cohere_api_key:
                import cohere
                self.cohere_client = cohere.ClientV2(api_key=settings.cohere_api_key)
        except Exception as e:
            print(f"Warning: Could not initialize Cohere: {e}")

    def _generate_mock_embedding(self, text: str, dim: int = 1024) -> List[float]:
        """Generate deterministic mock embedding from text hash"""
        hash_val = hashlib.sha256(text.encode()).digest()
        embedding = []
        for i in range(dim):
            byte_idx = i % len(hash_val)
            embedding.append((int(hash_val[byte_idx]) - 128) / 128.0)
        norm = sum(x**2 for x in embedding) ** 0.5
        if norm > 0:
            embedding = [x / norm for x in embedding]
        return embedding

    def embed_query(self, query: str) -> List[float]:
        """Generate embedding for user query"""
        if self.cohere_client:
            try:
                response = self.cohere_client.embed(
                    model="embed-english-v3.0",
                    input_type="search_query",
                    texts=[query]
                )
                return response.embeddings[0]
            except Exception as e:
                print(f"Cohere embedding failed, using mock: {e}")
                return self._generate_mock_embedding(query)
        else:
            # Use mock embedding for development
            return self._generate_mock_embedding(query)

    def retrieve_context(self, query_embedding: List[float], limit: int = 5) -> List[Dict]:
        """Retrieve relevant textbook chunks"""
        return self.retrieval_service.retrieve(query_embedding, limit=limit)

    def generate_answer(self, query: str, context_chunks: List[Dict]) -> str:
        """Generate answer using Cohere LLM with context"""
        if not context_chunks:
            return "I could not find relevant information in the textbook to answer this question."

        # Build context string
        context_text = "\n\n".join([
            f"[From {chunk.get('module', 'Unknown')} - {chunk.get('title', 'Content')}]\n{chunk.get('text', '')}"
            for chunk in context_chunks
        ])

        prompt = f"""Answer the following question based on the provided textbook content.

Question: {query}

Textbook Context:
{context_text}

Answer: Keep the answer concise, informative, and grounded in the provided content. If the content doesn't directly address the question, say so."""

        if self.cohere_client:
            try:
                # Use latest available Cohere model
                response = self.cohere_client.chat(
                    model="command",  # Latest stable Cohere model
                    messages=[{"role": "user", "content": prompt}]
                )
                return response.message.content[0].text
            except Exception as e:
                # Fallback if LLM unavailable (common on free tier)
                return self._fallback_answer(query, context_chunks)
        else:
            return self._fallback_answer(query, context_chunks)

    def _fallback_answer(self, query: str, context_chunks: List[Dict]) -> str:
        """Fallback answer when Cohere is unavailable"""
        if not context_chunks:
            return "No relevant information found in textbook."

        # Simple extractive summarization
        answer = f"Based on the textbook content about {context_chunks[0].get('title', 'the topic')}:\n\n"
        for i, chunk in enumerate(context_chunks[:3], 1):
            text = chunk.get('text', '')
            if len(text) > 200:
                text = text[:200] + "..."
            answer += f"{i}. {text}\n\n"
        return answer

    def answer_question(self, query: str, top_k: int = 5) -> Dict:
        """Complete RAG pipeline: embed query -> retrieve context -> generate answer"""
        try:
            # Step 1: Embed query
            query_embedding = self.embed_query(query)

            # Step 2: Retrieve context
            context_chunks = self.retrieve_context(query_embedding, limit=top_k)

            # Step 3: Generate answer
            answer = self.generate_answer(query, context_chunks)

            return {
                "answer": answer,
                "sources": [
                    {
                        "text": chunk.get("text", "")[:100],
                        "title": chunk.get("title", ""),
                        "module": chunk.get("module", ""),
                        "relative_path": chunk.get("relative_path", ""),
                        "score": chunk.get("score", 0)
                    }
                    for chunk in context_chunks
                ],
                "success": True
            }

        except Exception as e:
            return {
                "answer": f"Error processing question: {str(e)}",
                "sources": [],
                "success": False
            }
