import json
import httpx
import pytest
from adora_harness.planner import KimiPlanner


def test_real_openai_protocol_and_single_choice(monkeypatch):
    monkeypatch.setenv('KIMI_API_KEY','test-only')
    seen=[]
    def respond(request):
        body=json.loads(request.content);seen.append(body)
        assert request.url.path=='/coding/v1/chat/completions'
        assert body['parallel_tool_calls'] is False
        assert body['tool_choice']=='auto'  # online Kimi rejects forced choice with thinking
        assert body['tools'][0]['function']['parameters']['properties']['choice']['enum']==['pick']
        return httpx.Response(200,json={'choices':[{'message':{'tool_calls':[{'function':{
            'name':'choose_next','arguments':'{"choice":"pick"}'}}]}}]})
    p=KimiPlanner();p.client.close()
    p.client=httpx.Client(base_url='https://api.kimi.com/coding/v1/',transport=httpx.MockTransport(respond))
    try:assert p.choose({'goal':'抓手柄','completed':{}},['pick'])=='pick'
    finally:p.close()


def test_model_cannot_invent_tool_or_shell(monkeypatch):
    monkeypatch.setenv('KIMI_API_KEY','test-only')
    p=KimiPlanner();p.client.close()
    p.client=httpx.Client(base_url='https://example.invalid/',transport=httpx.MockTransport(lambda r:httpx.Response(200,json={
        'choices':[{'message':{'tool_calls':[{'function':{'name':'choose_next','arguments':'{"choice":"shell"}'}}]}}]})))
    try:
        with pytest.raises(ValueError):p.choose({},['pick'])
    finally:p.close()


def test_camera_images_are_sent_as_images_not_file_names(monkeypatch):
    monkeypatch.setenv('KIMI_API_KEY','test-only')
    frame='data:image/jpeg;base64,/9j/test'
    def respond(request):
        body=json.loads(request.content)
        content=body['messages'][1]['content']
        assert content[0]['type']=='text'
        assert frame not in content[0]['text']
        assert content[1]=={'type':'image_url','image_url':{'url':frame}}
        return httpx.Response(200,json={'choices':[{'message':{'tool_calls':[{'function':{'name':'choose_next','arguments':'{"choice":"pick"}'}}]}}]})
    p=KimiPlanner();p.client.close()
    p.client=httpx.Client(base_url='https://example.invalid/',transport=httpx.MockTransport(respond))
    try:assert p.choose({'goal':'抓取手柄','visual_inputs':[frame]},['pick'])=='pick'
    finally:p.close()
